package frc.spectrumLib.swerve;

/**
 * Turns the requested chassis velocity into module setpoints the modules can follow, one
 * swerve-thread cycle at a time: team 254's SwerveSetpointGenerator, simplified and
 * allocation-free.
 *
 * <ol>
 *   <li>Desaturate the request so no wheel would exceed top speed.
 *   <li>Move the setpoint toward the request by the largest fraction {@code s} that keeps every
 *       wheel's speed change within {@code maxDriveAcceleration * dt} (bisection; s = 0 always
 *       fits). A near-reversal of every wheel brakes to zero first, so the wheels flip their drive
 *       direction instead of turning around. With a {@link DriveMotorLimit}, speeding up is also
 *       held to what the motor can give.
 *   <li>Turn each module toward its new direction (the short way) by at most {@code
 *       maxSteerVelocity * dt}; that rate is the steer velocity feedforward.
 * </ol>
 *
 * <p>Over 400 lines: one algorithm whose steps share state each cycle.
 *
 * <p>Index: {@link #reset} | {@link #generate} | reversal | outputs (setpoints, accelerations)
 */
public final class SwerveSetpointGenerator {
    private static final int BISECTION_STEPS = 12;
    private static final double STOPPED = 1e-3; // m/s

    private final double[] mx;
    private final double[] my;
    private final int n;

    // Last setpoint.
    private double pvx;
    private double pvy;
    private double pw;
    private final double[] lastVelocity;
    private final double[] lastAngle;

    private final double[] speed;
    private final double[] dir;
    private final double[] dx;
    private final double[] dy;
    private final double[] chassis = new double[3];

    private double lastFraction = 1.0;

    private final double[] velocity;
    private final double[] angle;
    private final double[] steerVelocity;
    private final double[] wheelAcceleration;
    private double accelerationX;
    private double accelerationY;
    private double angularAcceleration;

    public SwerveSetpointGenerator(double[] mx, double[] my) {
        this.mx = mx.clone();
        this.my = my.clone();
        n = mx.length;
        lastVelocity = new double[n];
        lastAngle = new double[n];
        speed = new double[n];
        dir = new double[n];
        dx = new double[n];
        dy = new double[n];
        velocity = new double[n];
        angle = new double[n];
        steerVelocity = new double[n];
        wheelAcceleration = new double[n];
        turnAtZero = new double[n];
        requestDir = new double[n];
        reachable = new double[n];
        speedUpDelta = new double[n];
    }

    /** Null for no motor limit. Swerve thread, between cycles. */
    public void setMotorLimit(DriveMotorLimit limit) {
        motorLimit = limit;
    }

    /** Battery voltage for the motor limit (V). Swerve thread, before generate. */
    public void setBusVoltage(double volts) {
        busVolts = volts;
    }

    /**
     * Starts from the modules' real motion (after neutral, X lock, or at boot).
     *
     * @param measuredVelocity wheel speeds (m/s)
     * @param measuredAngle module directions (rad)
     */
    public void reset(double[] measuredVelocity, double[] measuredAngle) {
        for (int i = 0; i < n; i++) {
            lastAngle[i] = measuredAngle[i];
            steerVelocity[i] = 0;
            wheelAcceleration[i] = 0;
            dx[i] = measuredVelocity[i] * Math.cos(measuredAngle[i]);
            dy[i] = measuredVelocity[i] * Math.sin(measuredAngle[i]);
        }
        SwerveMath.toChassisVelocities(dx, dy, mx, my, chassis);
        pvx = chassis[0];
        pvy = chassis[1];
        pw = chassis[2];
        accelerationX = accelerationY = angularAcceleration = 0;
        // Consistent with the fitted chassis velocity, so no first-step jump by the slip residual.
        for (int i = 0; i < n; i++) {
            lastVelocity[i] = along(pvx, pvy, pw, i, lastAngle[i]);
        }
    }

    /**
     * Outputs are in {@link #velocity()}, {@link #angle()} and {@link #steerVelocity()}.
     *
     * @param vx requested robot-frame velocity (m/s), already discretized
     * @param vy requested robot-frame velocity (m/s)
     * @param omega requested rotation (rad/s)
     * @param dt cycle period (s)
     * @param maxWheelVelocity top wheel speed (m/s)
     * @param maxDriveAcceleration largest wheel speed change (m/s^2)
     * @param maxSteerVelocity fastest module turn (rad/s)
     * @param pushing which wheels can push; others are not limited or counted (null: all)
     */
    public void generate(
            double vx,
            double vy,
            double omega,
            double dt,
            double maxWheelVelocity,
            double maxDriveAcceleration,
            double maxSteerVelocity,
            boolean[] pushing) {
        generate(
                vx,
                vy,
                omega,
                dt,
                maxWheelVelocity,
                maxDriveAcceleration,
                maxSteerVelocity,
                DEFAULT_STEER_ACCELERATION,
                pushing);
    }

    /** Rad/s^2: about half what an MK4i can do. */
    public static final double DEFAULT_STEER_ACCELERATION = 300;

    /**
     * @param maxSteerAcceleration how fast a module's turn rate may change (rad/s^2)
     */
    public void generate(
            double vx,
            double vy,
            double omega,
            double dt,
            double maxWheelVelocity,
            double maxDriveAcceleration,
            double maxSteerVelocity,
            double maxSteerAcceleration,
            boolean[] pushing) {
        this.pushing = pushing;
        // 1. Desaturate as a whole chassis velocity.
        SwerveMath.toSwerveModuleVelocities(vx, vy, omega, mx, my, speed, dir);
        // Where each wheel must point for the request, so a stopped robot turns its wheels first.
        for (int i = 0; i < n; i++) {
            requestDir[i] = speed[i] > STOPPED ? dir[i] : Double.NaN;
        }
        // Only wheels that push count: a free-rolling wheel may spin past top speed.
        double top = 0;
        for (int i = 0; i < n; i++) {
            if (pushes(i)) {
                top = Math.max(top, speed[i]);
            }
        }
        if (top > maxWheelVelocity && top > 1e-9) {
            double k = maxWheelVelocity / top;
            vx *= k;
            vy *= k;
            omega *= k;
        }

        // Near-reversal: brake to zero first, or the wheels follow the velocity around 180 deg;
        // from zero they flip instead (254's rule).
        if (reversesEveryWheel(vx, vy, omega)) {
            vx = vy = omega = 0;
            // Aiming the wheels at the request would stall the stop.
            java.util.Arrays.fill(requestDir, Double.NaN);
        }

        // 2. Largest step toward the request that every wheel's acceleration allows.
        double maxDelta = maxDriveAcceleration * dt;
        maxTurnStep = maxSteerVelocity * dt;
        for (int i = 0; i < n; i++) {
            speedUpDelta[i] =
                    motorLimit == null
                            ? maxDelta
                            : Math.min(
                                    maxDelta,
                                    motorLimit.maxSpeedUp(lastVelocity[i], busVolts) * dt);
        }
        // The step may not make a wheel turn further than it can this cycle (if already behind,
        // not worse), so the robot's direction never outruns its wheels.
        for (int i = 0; i < n; i++) {
            turnAtZero[i] = turnNeeded(pvx, pvy, pw, i);
            double rate =
                    Math.min(
                            maxSteerVelocity,
                            Math.abs(steerVelocity[i]) + maxSteerAcceleration * dt);
            reachable[i] = Math.min(maxTurnStep, rate * dt);
        }
        double s = 1.0;
        if (!fits(vx, vy, omega, 1.0, maxDelta)) {
            double lo = 0.0;
            double hi = 1.0;
            for (int k = 0; k < BISECTION_STEPS; k++) {
                double mid = (lo + hi) / 2;
                if (fits(vx, vy, omega, mid, maxDelta)) {
                    lo = mid;
                } else {
                    hi = mid;
                }
            }
            s = lo;
        }
        lastFraction = s;
        double dvx = s * (vx - pvx);
        double dvy = s * (vy - pvy);
        double dw = s * (omega - pw);
        pvx += dvx;
        pvy += dvy;
        pw += dw;
        // Robot frame turns with the robot: add the turn rate crossed with the velocity.
        accelerationX = dvx / dt - pw * pvy;
        accelerationY = dvy / dt + pw * pvx;
        angularAcceleration = dw / dt;

        // 3. Module targets for the new setpoint, steer rate limited.
        SwerveMath.toSwerveModuleVelocities(pvx, pvy, pw, mx, my, speed, dir);
        double maxTurn = maxSteerVelocity * dt;
        for (int i = 0; i < n; i++) {
            double target =
                    speed[i] > STOPPED
                            ? dir[i]
                            : Double.isNaN(requestDir[i]) ? lastAngle[i] : requestDir[i];
            double err = SwerveMath.angleModulus(target - lastAngle[i]);
            if (Math.abs(err) > Math.PI / 2) {
                err = SwerveMath.angleModulus(err + Math.PI);
            }
            // Trapezoid in turn rate, so the feedforward ends at zero on the request's direction.
            // Slow down for the turn left to the request, not this cycle's step: that step is only
            // as big as the current rate allows, which would cap turns near 3.3 rad/s.
            double left = err;
            if (!Double.isNaN(requestDir[i])) {
                double e = SwerveMath.angleModulus(requestDir[i] - lastAngle[i]);
                e = Math.abs(e) > Math.PI / 2 ? SwerveMath.angleModulus(e + Math.PI) : e;
                left = e * err > 0 && Math.abs(e) > Math.abs(err) ? e : err;
            }
            double stopRate = Math.sqrt(2 * maxSteerAcceleration * Math.abs(left));
            double rate = Math.copySign(Math.min(maxSteerVelocity, stopRate), err);
            double dv = maxSteerAcceleration * dt;
            rate = Math.max(steerVelocity[i] - dv, Math.min(steerVelocity[i] + dv, rate));
            double turn = rate * dt;
            // Land exactly only within the acceleration limit; otherwise keep slowing and come
            // back, since stopping dead from a fast turn jolts the steer motors.
            if (Math.abs(turn) > Math.abs(err) && Math.abs(err / dt - steerVelocity[i]) <= dv) {
                turn = err;
                rate = turn / dt;
            }
            turn = Math.max(-maxTurn, Math.min(maxTurn, turn));
            angle[i] = SwerveMath.angleModulus(lastAngle[i] + turn);
            steerVelocity[i] = rate;
            // The wheel pushes only along where it points; fits() measures it the same way.
            double v = along(pvx, pvy, pw, i, angle[i]);
            // Turning also changes the speed along the wheel; limit that change too.
            velocity[i] = step(lastVelocity[i], v, maxDelta, speedUpDelta[i]);
            wheelAcceleration[i] = (velocity[i] - lastVelocity[i]) / dt;
            lastAngle[i] = angle[i];
            lastVelocity[i] = velocity[i];
        }
    }

    /** Whether moving the fraction {@code s} toward the request keeps every wheel in limits. */
    private boolean fits(double vx, double vy, double omega, double s, double maxDelta) {
        double cx = pvx + s * (vx - pvx);
        double cy = pvy + s * (vy - pvy);
        double cw = pw + s * (omega - pw);
        for (int i = 0; i < n; i++) {
            if (!pushes(i)) {
                continue; // passive: not ours to limit
            }
            // Same quantity as the stored speed, so s = 0 always fits.
            double v = along(cx, cy, cw, i, lastAngle[i]);
            // The limits step() applies: any change, and growth in speed.
            if (Math.abs(v - lastVelocity[i]) > maxDelta + 1e-9
                    || Math.abs(v) - Math.abs(lastVelocity[i]) > speedUpDelta[i] + 1e-9) {
                return false;
            }
            if (turnNeeded(cx, cy, cw, i) > Math.max(reachable[i], turnAtZero[i]) + 1e-9) {
                return false;
            }
        }
        return true;
    }

    /** At most {@code maxDelta}, and {@code speedUp} while the speed's size grows. */
    private static double step(double last, double target, double maxDelta, double speedUp) {
        double v = Math.max(last - maxDelta, Math.min(last + maxDelta, target));
        double cap = Math.abs(last) + speedUp;
        if (Math.abs(v) > cap) {
            v = Math.copySign(cap, v);
        }
        return v;
    }

    private DriveMotorLimit motorLimit;
    private double busVolts = 12.0;
    private final double[] speedUpDelta;
    private boolean[] pushing;
    private double maxTurnStep;
    private final double[] turnAtZero;
    private final double[] requestDir;
    private final double[] reachable;

    /** Rad, the short way, for wheel {@code i} to follow the chassis motion; 0 if nearly still. */
    private double turnNeeded(double vx, double vy, double omega, int i) {
        double mvx = vx - omega * my[i];
        double mvy = vy + omega * mx[i];
        if (Math.hypot(mvx, mvy) <= STOPPED) {
            if (Double.isNaN(requestDir[i])) {
                return 0;
            }
            double e = Math.abs(SwerveMath.angleModulus(requestDir[i] - lastAngle[i]));
            return Math.min(e, Math.PI - e);
        }
        double err = Math.abs(SwerveMath.angleModulus(Math.atan2(mvy, mvx) - lastAngle[i]));
        return Math.min(err, Math.PI - err); // backward is as good as turning around
    }

    // A reversal is over 150 deg from the wheel's motion: a stick swept in a circle runs 80-110
    // deg ahead of the wheels, and braking for that would stop them on every pass.
    private static final double REVERSAL_COS = Math.cos(Math.toRadians(150));

    /** Every moving pushing wheel is asked to reverse, and at least one is. */
    private boolean reversesEveryWheel(double vx, double vy, double omega) {
        boolean any = false;
        for (int i = 0; i < n; i++) {
            double nowX = pvx - pw * my[i];
            double nowY = pvy + pw * mx[i];
            double wantX = vx - omega * my[i];
            double wantY = vy + omega * mx[i];
            double now = Math.hypot(nowX, nowY);
            double want = Math.hypot(wantX, wantY);
            if (!pushes(i) || now <= STOPPED || want <= STOPPED) {
                continue;
            }
            if (nowX * wantX + nowY * wantY > REVERSAL_COS * now * want) {
                return false;
            }
            any = true;
        }
        return any;
    }

    private boolean pushes(int i) {
        return pushing == null || pushing[i];
    }

    private double along(double vx, double vy, double omega, int i, double a) {
        double mvx = vx - omega * my[i];
        double mvy = vy + omega * mx[i];
        return mvx * Math.cos(a) + mvy * Math.sin(a);
    }

    /** Fraction of the way to the request taken: 1 when not limited. */
    public double lastFraction() {
        return lastFraction;
    }

    /** Wheel speeds (m/s), signed: negative drives the wheel backward. */
    public double[] velocity() {
        return velocity;
    }

    public double[] angle() {
        return angle;
    }

    /** Module turn rates (rad/s), the steer velocity feedforward. */
    public double[] steerVelocity() {
        return steerVelocity;
    }

    /** Each wheel's planned speed change along where it points (m/s^2). */
    public double[] wheelAcceleration() {
        return wheelAcceleration;
    }

    /** Planned robot acceleration along robot x, as the floor sees it (m/s^2). */
    public double accelerationX() {
        return accelerationX;
    }

    /** Planned robot acceleration along robot y, as the floor sees it (m/s^2). */
    public double accelerationY() {
        return accelerationY;
    }

    /** Planned turn acceleration (rad/s^2). */
    public double angularAcceleration() {
        return angularAcceleration;
    }
}
