package org.firstinspires.ftc.teamcode.xcentrics.components.live;

import com.bylazar.field.FieldManager;
import com.bylazar.field.PanelsField;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.xcentrics.components.Component;
import org.firstinspires.ftc.teamcode.xcentrics.robots.LiveRobot;
import org.firstinspires.ftc.teamcode.xcentrics.util.qus.DcMotorQUS;

import java.util.Map;
import java.util.TreeMap;

/**
 * Continuous turret (motor + relative encoder, power PID on wrapped error) and flywheel.
 * Robot-relative angle: 0 = robot forward, counter-clockwise positive, radians.
 *
 * Power PID is used instead of RUN_TO_POSITION so there is no unwrapped tick target to
 * accumulate: every loop takes the shortest path to the goal.
 */
public class Turret extends Component {

    // ================= TODO: HARDWARE =================
    public static String TURRET_MOTOR = "TODO_turret";
    public static String FLYWHEEL_1 = "TODO_flywheel1";
    public static String FLYWHEEL_2 = null;              // set a name if you have two
    /** Set so POSITIVE power turns the turret CCW (seen from above). */
    public static DcMotorSimple.Direction TURRET_DIR = DcMotorSimple.Direction.FORWARD;
    public static DcMotorSimple.Direction FLY_1_DIR = DcMotorSimple.Direction.FORWARD;
    public static DcMotorSimple.Direction FLY_2_DIR = DcMotorSimple.Direction.REVERSE;
    /** Motor encoder ticks per ONE TURRET revolution (includes gearing). 0 = not set. */
    public static double TICKS_PER_TURRET_REV = 0;
    /** Turret angle at the moment the encoder is zeroed. */
    public static double START_ANGLE_DEG = 0;
    /** Set false (e.g. in TeleOp, before constructing) to keep the zero from Auto. */
    public static boolean RESET_ENCODER_ON_INIT = true;

    // ================= TODO: GEOMETRY =================
    public static double OFFSET_FORWARD_IN = 0;
    public static double OFFSET_LEFT_IN = 0;

    // ========== TODO: AIM POINTS (Pedro inches, NaN = not set) ==========
    // Rows follow HiveTarget order. "Left/right" means the same as FieldSide below.
    public static double[][] RED_TARGETS = {
            {Double.NaN, Double.NaN},   // LEFT_SIDE_LEFT_POINT
            {Double.NaN, Double.NaN},   // LEFT_SIDE_RIGHT_POINT
            {Double.NaN, Double.NaN},   // RIGHT_SIDE_LEFT_POINT
            {Double.NaN, Double.NaN},   // RIGHT_SIDE_RIGHT_POINT
    };
    public static double[][] BLUE_TARGETS = {
            {Double.NaN, Double.NaN},   // LEFT_SIDE_LEFT_POINT
            {Double.NaN, Double.NaN},   // LEFT_SIDE_RIGHT_POINT
            {Double.NaN, Double.NaN},   // RIGHT_SIDE_LEFT_POINT
            {Double.NaN, Double.NaN},   // RIGHT_SIDE_RIGHT_POINT
    };

    // ================= TODO: FIELD SIDE =================
    public static Axis CENTERLINE_AXIS = Axis.X;            // which pose value splits the field
    public static double FIELD_CENTERLINE_INCHES = 72.0;
    public static double SIDE_HYSTERESIS_INCHES = 4.0;
    public static boolean LOW_COORDINATE_IS_LEFT = true;    // as Red sees it
    public static boolean BLUE_MIRRORS_LEFT_RIGHT = true;   // Blue's left = Red's right

    // ================= TARGET RULES =================
    public static HiveTarget LEFT_FIELD_DEFAULT = HiveTarget.LEFT_SIDE_RIGHT_POINT;
    public static HiveTarget RIGHT_FIELD_DEFAULT = HiveTarget.RIGHT_SIDE_LEFT_POINT;
    public static boolean useVisionForTargetPoint = false;
    /** With vision on: AUDIENCE_UP picks this side's left point (false = right). */
    public static boolean AUDIENCE_UP_PICKS_LEFT_POINT = true;

    // ================= TUNING =================
    public static double KP = 0.8, KI = 0.0, KD = 0.03;  // starting points, per radian
    public static double KS = 0.0;                       // static friction power
    public static double KV_ROBOT_TURN = 0.0;            // power per rad/s of robot rotation
    public static double I_ZONE_RAD = Math.toRadians(10);
    public static double MAX_POWER = 0.6;
    public static double AIM_TOLERANCE_DEG = 2.0;

    public static double FLY_P = 0, FLY_I = 0, FLY_D = 0, FLY_F = 0; // all 0 = SDK defaults
    public static double FLY_TOLERANCE = 40;             // ticks/s
    public static long AT_SPEED_HOLD_MS = 100;

    /** distance (in) -> flywheel velocity (ticks/s). Empty = flywheel stays off. */
    public static final TreeMap<Double, Double> SHOT_TABLE = new TreeMap<>();
    static {
        // TODO: add measured points, e.g. SHOT_TABLE.put(distanceInches, ticksPerSecond);
    }

    public static boolean LEAD_ENABLED = false;
    public static double TOF_SECONDS_PER_INCH = 0;       // measure from slow-motion video
    public static boolean DEBUG_DRAW = false;

    /** Target velocity minus measured velocity, ticks/s. */
    public static double flyError = 0;

    public enum Mode { IDLE, HOLD, MANUAL, AUTO_AIM }
    public enum Axis { X, Y }
    public enum FieldSide { LEFT, RIGHT }
    public enum SelectionReason { MANUAL, VISION_TIP, SIDE_DEFAULT }
    public enum HiveTarget {
        LEFT_SIDE_LEFT_POINT, LEFT_SIDE_RIGHT_POINT,
        RIGHT_SIDE_LEFT_POINT, RIGHT_SIDE_RIGHT_POINT
    }

    // No initializers on hardware: they would run AFTER registerHardware and wipe it.
    private DcMotorQUS turret, fly1, fly2;

    private Mode mode = Mode.IDLE;
    private HiveTarget activeTarget, manualTarget;
    private SelectionReason reason = SelectionReason.SIDE_DEFAULT;
    private Vision.HiveTipState tipState = Vision.HiveTipState.UNKNOWN;
    private FieldSide side;              // null until the first pose reading
    private boolean sideIsForRed;
    private boolean targetChanged = true;
    private double targetX = Double.NaN, targetY = Double.NaN;
    private boolean shooterEnabled = false;
    private double manualPower, aimOffsetRad, holdAngle;
    private double angle, error, integral, lastError;
    private double distance = Double.NaN;
    private double targetVelocity, measuredVelocity, velocityOverride;
    private double lastPower;
    private long lastLoopNanos, atSpeedSinceMs;
    private boolean aimValid;

    public Turret(LiveRobot robot) {
        super(robot);
        name = "Turret";
    }

    @Override
    public void registerHardware(HardwareMap hwmap) {
        turret = find(hwmap, TURRET_MOTOR);
        fly1 = find(hwmap, FLYWHEEL_1);
        fly2 = FLYWHEEL_2 == null ? null : find(hwmap, FLYWHEEL_2);

        if (turret != null) {
            turret.motor.setDirection(TURRET_DIR);
            if (RESET_ENCODER_ON_INIT) turret.motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            turret.motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER); // encoder still reads
            turret.motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
        setupFlywheel(fly1, FLY_1_DIR);
        setupFlywheel(fly2, FLY_2_DIR);
        if (TICKS_PER_TURRET_REV <= 0) robot.addWarning("Turret: TICKS_PER_TURRET_REV not set");
        if (SHOT_TABLE.isEmpty()) robot.addWarning("Turret: SHOT_TABLE empty");
    }

    private DcMotorQUS find(HardwareMap hwmap, String deviceName) {
        DcMotorEx m = hwmap.tryGet(DcMotorEx.class, deviceName);
        if (m == null) robot.addWarning("Turret: missing motor " + deviceName);
        return m == null ? null : new DcMotorQUS(m);
    }

    private void setupFlywheel(DcMotorQUS q, DcMotorSimple.Direction dir) {
        if (q == null) return;
        DcMotorEx m = q.motor;
        m.setDirection(dir);
        m.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        if (FLY_P != 0 || FLY_I != 0 || FLY_D != 0 || FLY_F != 0) {
            m.setVelocityPIDFCoefficients(FLY_P, FLY_I, FLY_D, FLY_F);
        }
    }

    @Override
    public void update(LinearOpMode opmode) {
        super.update(opmode);
        if (status != STATUS_ONLINE) return;

        long now = System.nanoTime();
        double dt = lastLoopNanos == 0 ? 0 : Math.min((now - lastLoopNanos) / 1e9, 0.1);
        lastLoopNanos = now;

        LiveRobot live = (LiveRobot) robot;
        Pose pose = live.getRobotPose();
        double h = pose.heading();
        double offX = OFFSET_FORWARD_IN * Math.cos(h) - OFFSET_LEFT_IN * Math.sin(h);
        double offY = OFFSET_FORWARD_IN * Math.sin(h) + OFFSET_LEFT_IN * Math.cos(h);
        double tx = pose.x() + offX;
        double ty = pose.y() + offY;

        HiveTarget selected = selectActiveTarget(pose, tipState);
        if (selected != activeTarget) {
            activeTarget = selected;
            integral = 0;
            targetChanged = true;   // no derivative kick from the jump
        }
        double[] point = targets()[activeTarget.ordinal()];
        targetX = point[0];
        targetY = point[1];
        double goalX = targetX;     // lead compensation shifts these copies only
        double goalY = targetY;
        aimValid = Double.isFinite(goalX) && Double.isFinite(goalY);

        double omega = 0;
        if (aimValid) {
            omega = live.follower.velocity().omega;
            if (LEAD_ENABLED) {
                // turret velocity = robot velocity + omega x offset
                double vx = live.follower.velocity().vx - omega * offY;
                double vy = live.follower.velocity().vy + omega * offX;
                double tof = Math.hypot(goalX - tx, goalY - ty) * TOF_SECONDS_PER_INCH;
                goalX -= vx * tof;
                goalY -= vy * tof;
            }
            distance = Math.hypot(goalX - tx, goalY - ty);
        } else {
            distance = Double.NaN;
        }

        updateTurret(tx, ty, h, goalX, goalY, omega, dt);
        updateFlywheel();

        // Send everything queued this loop
        if (turret != null) turret.update();
        if (fly1 != null) fly1.update();
        if (fly2 != null) fly2.update();

        if (DEBUG_DRAW) draw(tx, ty, h);
    }

    private void updateTurret(double tx, double ty, double heading,
                              double goalX, double goalY, double omega, double dt) {
        if (turret == null || TICKS_PER_TURRET_REV <= 0) return;
        angle = wrap(turret.motor.getCurrentPosition() / TICKS_PER_TURRET_REV * 2 * Math.PI
                + Math.toRadians(START_ANGLE_DEG));

        if (mode == Mode.MANUAL) { setTurretPower(manualPower); return; }
        if (mode == Mode.IDLE || (mode == Mode.AUTO_AIM && !aimValid)) { setTurretPower(0); return; }

        double target = mode == Mode.HOLD
                ? holdAngle
                : Math.atan2(goalY - ty, goalX - tx) - heading + aimOffsetRad;

        double newError = wrap(target - angle);
        // Near +/-180 both directions are equally short: keep the previous one to avoid chatter.
        if (!targetChanged && Math.abs(newError) > Math.toRadians(170) && newError * lastError < 0) {
            newError += Math.copySign(2 * Math.PI, lastError);
        }
        error = newError;

        double derivative = !targetChanged && dt > 0 ? wrap(error - lastError) / dt : 0;
        targetChanged = false;
        integral = Math.abs(error) < I_ZONE_RAD ? integral + error * dt : 0;
        lastError = error;

        double power = KP * error + KI * integral + KD * derivative;
        if (Math.abs(error) > Math.toRadians(AIM_TOLERANCE_DEG)) power += Math.copySign(KS, error);
        if (mode == Mode.AUTO_AIM) power -= KV_ROBOT_TURN * omega; // counter chassis rotation
        setTurretPower(power);
    }

    private void updateFlywheel() {
        targetVelocity = 0;
        if (shooterEnabled) {
            if (velocityOverride > 0) targetVelocity = velocityOverride;
            else if (Double.isFinite(distance)) targetVelocity = lookup(distance);
        }
        if (fly1 == null) return;

        fly1.queue_velocity(targetVelocity);
        if (fly2 != null) fly2.queue_velocity(targetVelocity);

        measuredVelocity = fly1.motor.getVelocity();
        if (fly2 != null) measuredVelocity = (measuredVelocity + fly2.motor.getVelocity()) / 2;
        flyError = targetVelocity - measuredVelocity;

        boolean inBand = targetVelocity > 0 && Math.abs(flyError) <= FLY_TOLERANCE;
        if (!inBand) atSpeedSinceMs = 0;
        else if (atSpeedSinceMs == 0) atSpeedSinceMs = System.currentTimeMillis();
    }

    /** Linear interpolation, clamped to the table's end values. */
    private static double lookup(double d) {
        Map.Entry<Double, Double> lo = SHOT_TABLE.floorEntry(d);
        Map.Entry<Double, Double> hi = SHOT_TABLE.ceilingEntry(d);
        if (lo == null && hi == null) return 0;
        if (lo == null) return hi.getValue();
        if (hi == null || hi.getKey().equals(lo.getKey())) return lo.getValue();
        double t = (d - lo.getKey()) / (hi.getKey() - lo.getKey());
        return lo.getValue() + t * (hi.getValue() - lo.getValue());
    }

    /** The ONLY place a target is chosen. Priority: manual, vision tip, field side. */
    private HiveTarget selectActiveTarget(Pose robotPose, Vision.HiveTipState tip) {
        updateSide(robotPose);      // tracked even during manual override, for telemetry
        if (manualTarget != null) {
            reason = SelectionReason.MANUAL;
            return manualTarget;
        }
        if (useVisionForTargetPoint && tip != Vision.HiveTipState.UNKNOWN) {
            reason = SelectionReason.VISION_TIP;
            boolean left = (tip == Vision.HiveTipState.AUDIENCE_UP) == AUDIENCE_UP_PICKS_LEFT_POINT;
            if (side == FieldSide.LEFT) {
                return left ? HiveTarget.LEFT_SIDE_LEFT_POINT : HiveTarget.LEFT_SIDE_RIGHT_POINT;
            }
            return left ? HiveTarget.RIGHT_SIDE_LEFT_POINT : HiveTarget.RIGHT_SIDE_RIGHT_POINT;
        }
        reason = SelectionReason.SIDE_DEFAULT;
        return side == FieldSide.LEFT ? LEFT_FIELD_DEFAULT : RIGHT_FIELD_DEFAULT;
    }

    private void updateSide(Pose pose) {
        boolean red = robot.isRed();
        if (side != null && red != sideIsForRed) side = null; // alliance changed
        sideIsForRed = red;

        boolean leftIsLow = LOW_COORDINATE_IS_LEFT ^ (!red && BLUE_MIRRORS_LEFT_RIGHT);
        double offset = (CENTERLINE_AXIS == Axis.X ? pose.x() : pose.y()) - FIELD_CENTERLINE_INCHES;
        FieldSide here = (offset < 0) == leftIsLow ? FieldSide.LEFT : FieldSide.RIGHT;

        if (side == null || Math.abs(offset) > SIDE_HYSTERESIS_INCHES) side = here;
    }

    private double[][] targets() {
        return robot.isRed() ? RED_TARGETS : BLUE_TARGETS;
    }

    private void setTurretPower(double p) {
        p = Range.clip(p, -MAX_POWER, MAX_POWER);
        if (Math.abs(p - lastPower) > 0.005 || (p == 0 && lastPower != 0)) {
            turret.queue_power(p);
            lastPower = p;
        }
    }

    public static double wrap(double a) {
        return Math.atan2(Math.sin(a), Math.cos(a));
    }

    private void draw(double tx, double ty, double heading) {
        FieldManager field = PanelsField.INSTANCE.getField();
        double[][] points = targets();
        for (HiveTarget t : HiveTarget.values()) {
            double[] p = points[t.ordinal()];
            if (!Double.isFinite(p[0] + p[1])) continue;
            boolean active = t == activeTarget;
            field.setStyle(active ? "green" : "transparent", active ? "white" : "gray", 1.5);
            field.moveCursor(p[0], p[1]);
            field.circle(active ? 3.0 : 2.0);
        }
        if (aimValid) {
            field.setStyle("transparent", "green", 2.0);
            field.moveCursor(tx, ty);
            field.line(targetX, targetY);                   // where we want to aim
            double a = heading + angle;
            field.setStyle("transparent", "orange", 2.0);
            field.moveCursor(tx, ty);
            field.line(tx + 24 * Math.cos(a), ty + 24 * Math.sin(a)); // where we point
        }
        // LiveRobot.drawRobotToPanels() sends the frame.
    }

    // ---------- public API ----------
    public void setMode(Mode m) {
        if (m == mode) return;
        if (m == Mode.HOLD) holdAngle = angle;
        integral = 0;
        lastError = 0;
        mode = m;
    }
    public void setManualPower(double p) { manualPower = p; }
    public void setAimOffsetDeg(double deg) { aimOffsetRad = Math.toRadians(deg); }
    /** Force one point. null returns to automatic selection. */
    public void setManualTarget(HiveTarget t) { manualTarget = t; }
    public void setHiveTipState(Vision.HiveTipState tip) { tipState = tip; }
    public HiveTarget getActiveTarget() { return activeTarget; }
    public FieldSide getFieldSide() { return side; }
    public void setShooterEnabled(boolean on) { shooterEnabled = on; }
    /** For building the shot table. 0 returns to table control. */
    public void setVelocityOverride(double ticksPerSec) { velocityOverride = ticksPerSec; }
    public double getDistanceToGoal() { return distance; }
    public double getAngleDeg() { return Math.toDegrees(angle); }

    public boolean isFlywheelAtSpeed() {
        return atSpeedSinceMs != 0 && System.currentTimeMillis() - atSpeedSinceMs >= AT_SPEED_HOLD_MS;
    }
    public boolean isTurretAimed() {
        return mode == Mode.AUTO_AIM && aimValid && turret != null && TICKS_PER_TURRET_REV > 0
                && Math.abs(error) <= Math.toRadians(AIM_TOLERANCE_DEG);
    }
    public boolean isReadyToShoot() {
        return shooterEnabled && isTurretAimed() && isFlywheelAtSpeed();
    }

    @Override
    public void startup() {
        super.startup();
        side = null;
        activeTarget = null;
        targetChanged = true;
    }

    @Override
    public void shutdown() {
        super.shutdown();
        shooterEnabled = false;
        stop(turret);
        stop(fly1);
        stop(fly2);
        lastPower = 0;
    }

    /** update() no longer runs after shutdown, so flush right away. */
    private static void stop(DcMotorQUS q) {
        if (q == null) return;
        q.queue_power(0);
        q.update();
    }

    @Override
    public void updateTelemetry(Telemetry telemetry) {
        super.updateTelemetry(telemetry);
        addData("Turret mode", mode);
        addData("Alliance", robot.isRed() ? "RED" : "BLUE");
        addData("Field side", side);
        addData("Target", activeTarget + " (" + reason + ")");
        addData("Target x, y", TELEMETRY_DECIMAL.format(targetX) + ", "
                + TELEMETRY_DECIMAL.format(targetY));
        addData("Turret deg", TELEMETRY_DECIMAL.format(Math.toDegrees(angle)));
        addData("Aim error deg", TELEMETRY_DECIMAL.format(Math.toDegrees(error)));
        addData("Goal dist in", TELEMETRY_DECIMAL.format(distance));
        addData("Fly target/actual", TELEMETRY_DECIMAL.format(targetVelocity)
                + " / " + TELEMETRY_DECIMAL.format(measuredVelocity));
        addData("Ready", isReadyToShoot());
    }
}