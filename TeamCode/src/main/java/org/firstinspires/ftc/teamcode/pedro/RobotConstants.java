package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

public final class RobotConstants {
    private RobotConstants() {}

    // Hardware Map Names (Make sure these match your Driver Station configuration)
    public static final String LIMELIGHT_NAME = "limelight";
    public static final String TURRET_SERVO_NAME = "turretS";
    public static final String HOOD_SERVO_NAME = "hood";
    public static final String SHOOTER_MAIN_MOTOR_NAME = "shooterMain"; // 72mm flywheel (6000 RPM)
    public static final String SHOOTER_TOP_MOTOR_NAME = "shooterTop";   // Second motor on the shared 72 mm flywheel shaft
    public static final String INTAKE1_MOTOR_NAME = "intake1";
    public static final String INTAKE2_MOTOR_NAME = "intake2";

    public static final String FRONT_LEFT_MOTOR_NAME = "lf";
    public static final String FRONT_RIGHT_MOTOR_NAME = "rf";
    public static final String BACK_LEFT_MOTOR_NAME = "lb";
    public static final String BACK_RIGHT_MOTOR_NAME = "rb";
    public static final String PINPOINT_NAME = "pinpoint";
    public static final String FLOWER_SERVO_NAME = "flower";

    // Motor Directions & Powers
    public static final DcMotor.Direction LEFT_DRIVE_DIRECTION = DcMotor.Direction.REVERSE;
    public static final DcMotor.Direction RIGHT_DRIVE_DIRECTION = DcMotor.Direction.FORWARD;
    public static final DcMotor.Direction INTAKE1_DIRECTION = DcMotor.Direction.REVERSE;
    public static final DcMotor.Direction INTAKE2_DIRECTION = DcMotor.Direction.REVERSE;
    public static final double INTAKE1_POWER = 1.0;
    public static final double INTAKE2_HOLD_POWER = 0.45;  // Draws ball up to ready position
    public static final double INTAKE2_FEED_POWER = 1.0;   // Pushes ball into shooter when firing
    public static final double AUTO_INTAKE_POWER = 0.8;

    // Limelight Pipeline & Timing
    public static final int APRILTAG_PIPELINE = 0;
    public static final int LIMELIGHT_POLL_RATE_HZ = 100;
    public static final long MAX_FRAME_AGE_MS = 250;

    // Physical Camera & Hive Geometry
    public static final double CAMERA_HEIGHT_IN = 42.0 / 2.54; // Limelight 3A lens center, 42 cm above floor
    public static final double MOUNT_ANGLE_DEG = 24.5;
    // Eight lens-to-cluster samples, measured distances 54.00 to 79.75 inches.
    public static final double DISTANCE_SCALE = 1.1188;
    public static final double DISTANCE_OFFSET_IN = -8.034;
    public static final double CALIBRATION_MIN_RAW_IN = 55.52;
    public static final double CALIBRATION_MAX_RAW_IN = 79.22;
    public static final double AIM_KP = 0.16;
    public static final double TARGET_HEIGHT_IN = 49.5;    // Height of the 4-tag row center
    // All four hive rows use 3.25-inch tags and edge gaps of 0.50, 2.20, 0.50 inches.
    public static final double INNER_TAG_OFFSET_IN = (3.25 + 2.20) / 2.0;
    public static final double OUTER_TAG_OFFSET_IN = INNER_TAG_OFFSET_IN + 3.25 + 0.50;

    public static final double RED_HIVE_X = 46.5;
    public static final double BLUE_HIVE_X = 46.5;
    public static final double HIVE_Y = 0.0;

    public static final double AUDIENCE_SHOT_LINE_START_X = 0.0;
    public static final double AUDIENCE_SHOT_LINE_END_X = 0.0;
    public static final double AUDIENCE_SHOT_LINE_Y = 0.0;
    public static final double SCORING_SHOT_LINE_START_X = 0.0;
    public static final double SCORING_SHOT_LINE_END_X = 0.0;
    public static final double SCORING_SHOT_LINE_Y = 0.0;
    public static final double SHOOTING_ZONE_HALF_WIDTH_IN = 10.0;

    // Turret Servo Calibration
    public static final double SERVO_LEFT_180_POS = 0.04;
    public static final double SERVO_FORWARD_0_POS = 0.50;
    public static final double SERVO_RIGHT_180_POS = 0.96;
    public static final double POS_PER_DEGREE =
            (SERVO_RIGHT_180_POS - SERVO_FORWARD_0_POS) / 180.0;

    // Turret PD Control & Update Timing
    public static final double TURN_SIGN = 1.0;
    public static final double AIM_KD = 0.04;
    public static final double MAX_STEP_PER_UPDATE = 0.008;
    public static final long SERVO_UPDATE_INTERVAL_MS = 40;

    // Error Tolerances
    public static final double DEADBAND_DEG = 1.2;
    public static final double AIM_TOLERANCE_DEG = 1.5;

    // Two 6000 RPM motors, both belted 1:1 to the same flywheel (28.0 ticks/rev)
    public static final DcMotor.Direction SHOOTER_MAIN_DIRECTION = DcMotor.Direction.REVERSE;
    public static final DcMotor.Direction SHOOTER_TOP_DIRECTION = DcMotor.Direction.FORWARD;
    public static final double SHOOTER_TICKS_PER_REV = 28.0;

    public static final double AUTO_FLOWER_UP_POSITION = 0.88;
    public static final double AUTO_FLOWER_DOWN_POSITION = 0.335;


    // Baselines for the legacy PID tuner only.
    public static final PIDFCoefficients AUTO_MAIN_FLYWHEEL_PIDF =
            new PIDFCoefficients(8.0, 0.0, 0.0, 14.37);
    public static final PIDFCoefficients AUTO_TOP_FLYWHEEL_PIDF =
            new PIDFCoefficients(8.0, 0.0, 0.0, 15.81);

    // TeleOp Constants
    public static final double TELEOP_MAIN_SHOOTER_P = 4.0;
    public static final double TELEOP_MAIN_SHOOTER_I = 0.05;
    public static final double TELEOP_MAIN_SHOOTER_D = 0.00;
    public static final double TELEOP_MAIN_SHOOTER_F = 14.0;

    public static final double TELEOP_TOP_SHOOTER_P = 1.7;
    public static final double TELEOP_TOP_SHOOTER_I = 0.10;
    public static final double TELEOP_TOP_SHOOTER_D = 0.00;
    public static final double TELEOP_TOP_SHOOTER_F = 13.65;

    public static final double TELEOP_MAIN_SHOOTER_PRESET = 980.0;
    public static final double TELEOP_TOP_SHOOTER_PRESET = 1050.0;

    public static final double TELEOP_FLOWER_UP_POSITION = 0.88;
    public static final double TELEOP_FLOWER_DOWN_POSITION = 0.335;
    public static final double TELEOP_SHOOTER_VELOCITY_STEP = 10.0;
    public static final double TELEOP_INTAKE_FORWARD_POWER = 0.8;
    public static final double TELEOP_INTAKE_REVERSE_TRIGGER_THRESHOLD = 0.12;
    public static final double TELEOP_INTAKE1_REVERSE_POWER = -0.8;
    public static final double TELEOP_INTAKE_SPINUP_VELOCITY = 800.0;
    public static final double TELEOP_INTAKE_JAM_START_VELOCITY = 200.0;
    public static final double TELEOP_INTAKE_JAM_RECOVERY_VELOCITY = 400.0;
    public static final double TELEOP_INTAKE_JAM_CONFIRM_MS = 50.0;
    public static final double TELEOP_TURRET_POSITION_STEP = 0.001;

    // Spin Control: 72 mm flywheel (1:1) vs. 17 mm roller (3:1 overdrive)
    // Matched surface speed ratio = 72 / (17 * 3) = 1.412
    public static final double TOP_ROLLER_RPM_OFFSET = 0.0;
    public static final double TOP_ROLLER_RPM_RATIO = 1.412;

    // No-target fallback and motor limits.
    // Keep the flywheel at the lowest calibrated shot speed while automatic spin is armed.
    public static final double AUTO_STANDBY_TICKS_PER_SECOND = 1410.0;
    public static final double BASE_SHOOTER_RPM =
            AUTO_STANDBY_TICKS_PER_SECOND * 60.0 / SHOOTER_TICKS_PER_REV;
    public static final double MAX_SHOOTER_RPM = 3800.0;
    public static final double SHOOTER_RPM_TOLERANCE = 75.0;
}
