package frc.robot.subsystems.pose;

import frc.robot.subsystems.swerve.Swerve;
import frc.robot.subsystems.vision.Vision;
import frc.spectrumLib.localization.TagEkf;
import frc.spectrumLib.localization.TagSighting;
import frc.spectrumLib.swerve.SwerveSample;
import frc.spectrumLib.telemetry.Alert;
import frc.spectrumLib.vision.VisionFrame;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import org.littletonrobotics.junction.Logger;
import org.wpilib.fields.Field;
import org.wpilib.fields.FieldTag;
import org.wpilib.math.estimator.SwerveDrivePoseEstimator;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.linalg.VecBuilder;

/**
 * Where the robot is on the field, from TagEKF ({@link TagEkf}): each odometry sample predicts and
 * each camera's tags correct at their capture time. WPILib's {@link SwerveDrivePoseEstimator} runs
 * beside it as a logged shadow, fed the same samples and checked multi-tag poses.
 *
 * <p>Seeding: a frame with two or more tags gives a whole pose ({@link #solve}), used only if it
 * passes the checks and the next such frame agrees; a seed also needs every tag within {@link
 * #SEED_RANGE}. Until then {@link #seeded} is false and nothing should drive to field positions. If
 * tags keep being rejected for a second while checked frames agree on a pose over {@link
 * #RESEED_DISTANCE} away, TagEKF is re-seeded there, so a wrong seed or a big hit cannot leave it
 * lost for good.
 *
 * <p>Index: constructor | {@link #onSample} | {@link #periodic} | {@link #onFrame} | {@link #solve}
 * | logging
 */
public final class Localization {
    private static final double MIN_BASELINE = 1.0;

    /** Farthest tag a frame's pose may use (m). */
    private static final double MAX_RANGE = 8.0;

    /** Farthest tag a seeding frame may have (m): seeds need better-measured tags. */
    private static final double SEED_RANGE = 6.0;

    private static final double MAX_HEADING_SPREAD = Math.toRadians(3);
    private static final double MAX_RESIDUAL = 0.15;
    private static final double AGREE_XY = 0.2;
    private static final double AGREE_HEADING = Math.toRadians(3);
    private static final double RESEED_DISTANCE = 0.5;

    /** Frame age (newest sample minus capture time) outside this is a clock problem (s). */
    private static final double MIN_AGE = -0.05;

    private static final double MAX_AGE = 0.3;

    /** Pose is null when not trusted; {@code check} says why. */
    record Solution(Pose2d pose, String check) {}

    private final TagEkf ekf;
    private final SwerveDrivePoseEstimator shadow;
    private final Map<Integer, Translation3d> tags = new HashMap<>();
    private final SwerveModulePosition[] positions;
    private final String[] cameraNames;
    private final double[] cameraToTag = new double[3];
    private final List<TagSighting> sightings = new ArrayList<>();
    private final Alert clockAlert =
            new Alert(
                    "Camera and swerve clocks disagree: vision frames are not used",
                    Alert.Level.HIGH);
    private boolean shadowSeeded;
    private Pose2d lastCandidate;
    private double newestSample = Double.NEGATIVE_INFINITY;
    private boolean headingFromGyro = true;
    private String seedCheck = "no multi-tag frame yet";
    private long seeds;
    private long reseeds;
    private long unknownTags;
    private double frameAge;
    private long rejectedAtMark;
    private long acceptedAtMark;
    private double markTime;
    private long loops;

    private final Swerve swerve;

    public Localization(Swerve swerve, Vision vision, Field field) {
        this.swerve = swerve;
        var locations = swerve.moduleLocations();
        ekf = new TagEkf(locations, PoseSettings.noise());
        double[] adaptive = PoseSettings.adaptive();
        ekf.setAdaptive(adaptive[0], adaptive[1]);
        positions = new SwerveModulePosition[locations.length];
        for (int i = 0; i < positions.length; i++) {
            positions[i] = new SwerveModulePosition();
        }
        shadow =
                new SwerveDrivePoseEstimator(
                        new SwerveDriveKinematics(locations),
                        new Rotation2d(),
                        positions,
                        new Pose2d());
        for (FieldTag t : field.getTags()) {
            tags.put(t.getID(), t.getPose().getTranslation());
        }
        cameraNames = vision.names();
        swerve.setSampleListener(this::onSample);
    }

    /** Main thread, from Swerve.updateInputs. */
    private void onSample(SwerveSample s, double heading, boolean fromGyro) {
        for (int i = 0; i < positions.length; i++) {
            positions[i].distance = s.distance[i];
            positions[i].angle = Rotation2d.fromRadians(s.angle[i]);
        }
        Rotation2d gyro = Rotation2d.fromRadians(heading);
        ekf.addOdometry(s.timestamp, gyro, positions);
        shadow.updateWithTime(s.timestamp, gyro, positions);
        newestSample = s.timestamp;
        headingFromGyro = fromGyro;
    }

    /**
     * Main loop, after Swerve.updateInputs and Vision.periodic.
     *
     * @param nowSeconds the robot clock (replayed), for the once-a-second lost check
     */
    public void periodic(Vision vision, double nowSeconds) {
        vision.forEachFrame(this::onFrame);
        if (nowSeconds - markTime >= 1.0) {
            markTime = nowSeconds;
            rejectedAtMark = ekf.getRejectedCount();
            acceptedAtMark = ekf.getAcceptedCount();
        }
        log();
    }

    /** Lost: 20 or more tags rejected and none accepted since the last mark. */
    private boolean lost() {
        return ekf.getRejectedCount() - rejectedAtMark >= 20
                && ekf.getAcceptedCount() == acceptedAtMark;
    }

    private void onFrame(int camera, Transform3d robotToCamera, VisionFrame f) {
        if (f.kind != VisionFrame.KIND_TAGS) {
            return;
        }
        double time = f.captureNanos * 1e-9;
        frameAge = newestSample - time;
        boolean clockOk = frameAge >= MIN_AGE && frameAge <= MAX_AGE;
        clockAlert.set(!clockOk);
        if (!clockOk || f.count == 0) {
            return;
        }
        sightings.clear();
        for (int i = 0; i < f.count; i++) {
            Translation3d tag = tags.get(f.id[i]);
            if (tag == null) {
                unknownTags++; // a wrong field file looks like this
                continue;
            }
            f.cameraToTarget(i, cameraToTag);
            sightings.add(
                    new TagSighting(
                            cameraNames[camera],
                            time,
                            f.id[i],
                            tag,
                            robotToCamera,
                            new Translation3d(cameraToTag[0], cameraToTag[1], cameraToTag[2]),
                            1.0));
        }
        if (sightings.size() >= 2) {
            Solution s = solve(sightings);
            seedCheck = s.check();
            if (s.pose() != null) {
                useChecked(s.pose(), time);
            }
        }
        ekf.addFrame(sightings);
    }

    /** Seeds or re-seeds TagEKF when two checked poses agree, and feeds the shadow. */
    private void useChecked(Pose2d pose, double time) {
        boolean agrees =
                lastCandidate != null
                        && lastCandidate.getTranslation().getDistance(pose.getTranslation())
                                < AGREE_XY
                        && Math.abs(
                                        lastCandidate
                                                .getRotation()
                                                .minus(pose.getRotation())
                                                .getRadians())
                                < AGREE_HEADING;
        lastCandidate = pose;
        double range = Double.POSITIVE_INFINITY, farthest = 0;
        for (TagSighting t : sightings) {
            range = Math.min(range, t.cameraToTag().getNorm());
            farthest = Math.max(farthest, t.cameraToTag().getNorm());
        }
        agrees &= farthest <= SEED_RANGE || ekf.isSeeded();
        if (agrees && !ekf.isSeeded()) {
            ekf.addPose(pose, time, 0.1, Math.toRadians(3));
            seeds++;
        } else if (agrees && !ekf.isHealthy()) {
            // NaN never recovers by itself, and the distance test below is false against NaN.
            ekf.reset(pose);
            reseeds++;
        } else if (agrees
                && lost()
                && ekf.getPose().getTranslation().getDistance(pose.getTranslation())
                        > RESEED_DISTANCE) {
            ekf.reset(pose);
            reseeds++;
        }
        if (!shadowSeeded) {
            if (agrees) {
                shadow.resetPose(pose);
                shadowSeeded = true;
            }
        } else {
            double xy = 0.05 + 0.02 * range * range / sightings.size();
            shadow.addVisionMeasurement(pose, time, VecBuilder.fill(xy, xy, 0.1 + 0.05 * range));
        }
    }

    /** Heading from the farthest-apart pair, position the mean over every tag. */
    static Solution solve(List<TagSighting> s) {
        int n = s.size();
        double[] rx = new double[n], ry = new double[n];
        for (int i = 0; i < n; i++) {
            double range = s.get(i).cameraToTag().getNorm();
            if (!Double.isFinite(range)) {
                // The checks below use ">", which NaN passes.
                return new Solution(null, "tag reading not finite");
            }
            if (range > MAX_RANGE) {
                return new Solution(null, "tag farther than 8 m");
            }
            Translation3d inRobot =
                    new Pose3d()
                            .transformBy(s.get(i).robotToCamera())
                            .transformBy(new Transform3d(s.get(i).cameraToTag(), new Rotation3d()))
                            .getTranslation();
            rx[i] = inRobot.getX();
            ry[i] = inRobot.getY();
        }
        int a = 0, b = 1;
        double far = -1;
        for (int i = 0; i < n; i++) {
            for (int j = i + 1; j < n; j++) {
                double d = baseline(s, i, j);
                if (d > far) {
                    far = d;
                    a = i;
                    b = j;
                }
            }
        }
        if (far < MIN_BASELINE) {
            return new Solution(null, "tags closer than 1 m");
        }
        double heading = pairHeading(s, rx, ry, a, b);
        for (int i = 0; i < n; i++) {
            for (int j = i + 1; j < n; j++) {
                if (baseline(s, i, j) >= MIN_BASELINE / 2
                        && Math.abs(
                                        Math.IEEEremainder(
                                                pairHeading(s, rx, ry, i, j) - heading,
                                                2 * Math.PI))
                                > MAX_HEADING_SPREAD) {
                    return new Solution(null, "tag pairs disagree on heading");
                }
            }
        }
        double c = Math.cos(heading), sn = Math.sin(heading);
        double x = 0, y = 0;
        for (int i = 0; i < n; i++) {
            x += s.get(i).tagField().getX() - (rx[i] * c - ry[i] * sn);
            y += s.get(i).tagField().getY() - (rx[i] * sn + ry[i] * c);
        }
        x /= n;
        y /= n;
        for (int i = 0; i < n; i++) {
            double ex = x + rx[i] * c - ry[i] * sn - s.get(i).tagField().getX();
            double ey = y + rx[i] * sn + ry[i] * c - s.get(i).tagField().getY();
            if (Math.hypot(ex, ey) > MAX_RESIDUAL) {
                return new Solution(null, "a tag is more than 15 cm off");
            }
        }
        return new Solution(new Pose2d(x, y, Rotation2d.fromRadians(heading)), "ok");
    }

    private static double baseline(List<TagSighting> s, int i, int j) {
        return Math.hypot(
                s.get(i).tagField().getX() - s.get(j).tagField().getX(),
                s.get(i).tagField().getY() - s.get(j).tagField().getY());
    }

    private static double pairHeading(List<TagSighting> s, double[] rx, double[] ry, int i, int j) {
        double field =
                Math.atan2(
                        s.get(j).tagField().getY() - s.get(i).tagField().getY(),
                        s.get(j).tagField().getX() - s.get(i).tagField().getX());
        return field - Math.atan2(ry[j] - ry[i], rx[j] - rx[i]);
    }

    /** Meaningful only when {@link #seeded}. */
    public Pose2d pose() {
        return ekf.getPose();
    }

    private void log() {
        Pose2d robot = ekf.getPose();
        Logger.recordOutput("Pose/Robot", robot);
        // Tilted by the Pigeon's roll and pitch, for AdvantageScope's 3D field.
        Logger.recordOutput("Pose/Robot3d", swerve.pose3d(robot));
        Logger.recordOutput("Pose/Seeded", ekf.isSeeded());
        // x, y (m), heading (rad).
        Logger.recordOutput("Pose/StdDevs", ekf.getStdDevs());
        Logger.recordOutput("Pose/Accepted", ekf.getAcceptedCount());
        // Reasons in Pose/RejectReasons.
        Logger.recordOutput("Pose/Rejected", ekf.getRejectedCount());
        Logger.recordOutput("Pose/Relocalizations", ekf.getRelocalizations());
        Logger.recordOutput("Pose/Seeds", seeds);
        Logger.recordOutput("Pose/Reseeds", reseeds);
        // "ok", or why the last multi-tag frame was not trusted.
        Logger.recordOutput("Pose/SeedCheck", seedCheck);
        Logger.recordOutput("Pose/NonFiniteSamples", ekf.getNonFiniteSamples());
        Logger.recordOutput("Pose/Healthy", ekf.isHealthy());
        Logger.recordOutput("Pose/UnknownTags", unknownTags);
        // Newest odometry sample minus last frame's capture time (s).
        Logger.recordOutput("Pose/FrameAgeSeconds", frameAge);
        // False: heading comes from the wheels.
        Logger.recordOutput("Pose/HeadingFromGyro", headingFromGyro);
        Pose2d shadowPose = shadow.getEstimatedPosition();
        Logger.recordOutput("Pose/Shadow/WPILib", shadowPose);
        // Distance from TagEKF (m).
        Logger.recordOutput(
                "Pose/Shadow/Delta",
                shadowPose.getTranslation().getDistance(robot.getTranslation()));
        if (loops++ % 50 == 0) {
            // "reason: n", every half second.
            Logger.recordOutput("Pose/RejectReasons", reasons());
        }
    }

    private String[] reasons() {
        var r = ekf.getRejectionCounts();
        String[] out = new String[r.size()];
        int i = 0;
        for (var e : r.entrySet()) {
            out[i++] = e.getKey() + ": " + e.getValue();
        }
        return out;
    }
}
