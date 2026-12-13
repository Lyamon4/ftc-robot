package org.firstinspires.ftc.teamcode.robot;

import com.bylazar.configurables.annotations.Configurable;

/**
 * Every hardware name and tunable number of the robot in one place.
 * Fields are public static, so Panels (http://192.168.43.1:8001,
 * Configurables tab) can change them live while an OpMode runs.
 *
 * Hardware names must match the robot configuration on the Driver Station.
 * A device that is missing from the configuration is skipped, so the code
 * runs on a half-built robot.
 */
@Configurable
public class RobotConfig {
    // ---- Hardware names ----
    public static String FLYWHEEL_A = "flywheelA";
    public static String FLYWHEEL_B = "flywheelB";
    public static String HOOD = "hood";
    public static String TURRET_A = "turretA";
    public static String TURRET_B = "turretB";
    public static String INTAKE = "intake";
    public static String TRANSFER = "transfer";
    public static String GATE = "gate";
    /** Distance sensor at the channel entrance: sees each ball go in. */
    public static String BALL_SENSOR = "ballSensor";
    public static String LIMELIGHT = "limelight";

    // ---- Flywheel ----
    /** Encoder ticks per flywheel turn: 28 for a bare REV HD Hex, x gearbox ratio. */
    public static double FLYWHEEL_TICKS_PER_REV = 28;
    public static boolean FLYWHEEL_A_REVERSED = false;
    public static boolean FLYWHEEL_B_REVERSED = true;
    public static double FLYWHEEL_P = 30, FLYWHEEL_I = 0, FLYWHEEL_D = 0, FLYWHEEL_F = 14;
    /** "At speed" when within this many rpm of the target. */
    public static double FLYWHEEL_TOLERANCE_RPM = 120;
    /** Distance to the hive cell, inches (ascending)... */
    public static double[] SHOT_DISTANCE_IN = {24, 36, 48, 60, 72, 96};
    /** ...the flywheel speed for it... */
    public static double[] SHOT_RPM = {2600, 2800, 3050, 3300, 3550, 4000};
    /** ...and the hood servo position for it. */
    public static double[] SHOT_HOOD = {0.20, 0.28, 0.36, 0.44, 0.50, 0.58};

    // ---- Turret (two Axon MAX through 60:24 / 32:80 gears, 1:1 overall) ----
    /** Turret degrees covered by servo positions 0..1 (Axon range x gear ratio). */
    public static double TURRET_SERVO_RANGE_DEG = 355;
    /** Servo position where the shooter points straight ahead. */
    public static double TURRET_CENTER_POSITION = 0.5;
    /** Soft limits so cables never wind up. */
    public static double TURRET_MIN_DEG = -170, TURRET_MAX_DEG = 170;
    public static boolean TURRET_B_REVERSED = false;
    /** Shooter direction relative to the robot's front, degrees, when centred. */
    public static double TURRET_MOUNT_OFFSET_DEG = 0;
    /** Fraction of the Limelight error corrected per loop. */
    public static double TURRET_VISION_GAIN = 0.5;
    /** "On target" when the aim error is under this. */
    public static double TURRET_TOLERANCE_DEG = 2.0;

    // ---- Intake and feeding ----
    public static double INTAKE_POWER = 1.0;
    public static double TRANSFER_INTAKE_POWER = 0.6;
    public static double TRANSFER_FEED_POWER = 1.0;
    public static double GATE_CLOSED = 0.0, GATE_OPEN = 0.5;
    /** A ball is in front of the sensor when closer than this, cm. */
    public static double BALL_SENSOR_CM = 6.0;
    /** Rule G407: never control more than 4 scoring elements. */
    public static int MAX_BALLS = 4;
    /** Feeding time per ball when shooting, seconds. */
    public static double FEED_TIME_PER_BALL = 0.35;

    // ---- Limelight ----
    public static int LIMELIGHT_PIPELINE = 0;
}
