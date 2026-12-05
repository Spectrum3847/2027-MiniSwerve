package frc.spectrumSim.field;

/**
 * Another robot on the sim field. It accelerates toward the velocity its {@link Behavior} gives, no
 * harder than its tires allow ({@link #friction} g), so in a pushing match the one with more
 * traction and weight wins.
 */
public final class SimRobot {
    private static final double GRAVITY = 9.81;

    /** The field-frame velocity the robot asks for this step. */
    public interface Behavior {
        /**
         * Fills {@code out} with the wanted field velocity: vx, vy (m/s), omega (rad/s).
         *
         * @param target the robot being simulated (ours), e.g. for a defender to chase
         * @param time seconds since the arena started
         */
        void want(Arena.Body self, Arena.Body target, double time, double[] out);
    }

    public final Arena.Body body = new Arena.Body();
    final Behavior behavior;

    /** Tire friction coefficient: most acceleration (and push) is this many g. */
    public final double friction;

    /** Top speed (m/s) and turn rate (rad/s). */
    public final double maxSpeed;

    public final double maxTurn;

    private final double[] want = new double[3];

    public SimRobot(
            double x,
            double y,
            double heading,
            double massKg,
            double length,
            double width,
            double friction,
            double maxSpeed,
            double maxTurn,
            Behavior behavior) {
        body.x = x;
        body.y = y;
        body.heading = heading;
        body.mass = massKg;
        // Uniform plate.
        body.inertia = massKg * (length * length + width * width) / 12;
        body.length = length;
        body.width = width;
        this.friction = friction;
        this.maxSpeed = maxSpeed;
        this.maxTurn = maxTurn;
        this.behavior = behavior;
    }

    void step(Arena.Body target, double time, double dt) {
        behavior.want(body, target, time, want);
        double wx = want[0], wy = want[1];
        double speed = Math.hypot(wx, wy);
        if (speed > maxSpeed) {
            wx *= maxSpeed / speed;
            wy *= maxSpeed / speed;
        }
        double dvx = wx - body.vx, dvy = wy - body.vy;
        double dv = Math.hypot(dvx, dvy);
        double most = friction * GRAVITY * dt; // tire limit this step
        if (dv > most) {
            dvx *= most / dv;
            dvy *= most / dv;
        }
        body.vx += dvx;
        body.vy += dvy;
        double wOmega = Math.max(-maxTurn, Math.min(maxTurn, want[2]));
        // Turning is traction-limited too: tire push at the corner radius, over inertia.
        double radius = Math.hypot(body.length, body.width) / 2;
        double mostTurn = most * radius * body.mass / body.inertia;
        body.omega += Math.max(-mostTurn, Math.min(mostTurn, wOmega - body.omega));
        body.x += body.vx * dt;
        body.y += body.vy * dt;
        body.heading += body.omega * dt;
    }

    /** Holds a spot; moves only when pushed harder than its tires hold. */
    public static Behavior parked() {
        return (self, target, time, out) -> {
            out[0] = 0;
            out[1] = 0;
            out[2] = 0;
        };
    }

    /** Drives back and forth between two points at {@code speed}, without turning. */
    public static Behavior shuttle(double x1, double y1, double x2, double y2, double speed) {
        double len = Math.hypot(x2 - x1, y2 - y1);
        if (len < 1e-3 || !(speed > 0)) {
            throw new IllegalArgumentException(
                    "shuttle needs two different points and a speed > 0");
        }
        return (self, target, time, out) -> {
            double period = 2 * len / speed;
            double phase = (time % period) / period;
            double tx = phase < 0.5 ? x2 : x1, ty = phase < 0.5 ? y2 : y1;
            double dx = tx - self.x, dy = ty - self.y;
            double d = Math.hypot(dx, dy);
            double v = Math.min(speed, 3 * d); // slow down near the end
            out[0] = d > 1e-6 ? dx / d * v : 0;
            out[1] = d > 1e-6 ? dy / d * v : 0;
            out[2] = 0;
        };
    }

    /** Drives at the simulated robot at {@code speed}, pushing into it and facing it. */
    public static Behavior defender(double speed) {
        return (self, target, time, out) -> {
            double dx = target.x - self.x, dy = target.y - self.y;
            double d = Math.hypot(dx, dy);
            out[0] = d > 1e-6 ? dx / d * speed : 0;
            out[1] = d > 1e-6 ? dy / d * speed : 0;
            double face = Math.atan2(dy, dx);
            out[2] = 4 * Math.IEEEremainder(face - self.heading, 2 * Math.PI);
        };
    }
}
