package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.hardware.DcMotor;

public final class RobotConstants {
    private RobotConstants() {}

    // Hardware Map Names (Make sure these match your Driver Station configuration)
    public static final String LIMELIGHT_NAME = "limelight";
    public static final String TURRET_SERVO_NAME = "turretS";
    public static final String SHOOTER_MAIN_MOTOR_NAME = "shooterMain"; // 72mm flywheel (6000 RPM)
    public static final String SHOOTER_TOP_MOTOR_NAME = "shooterTop";   // 17mm roller, 3:1 gear ratio (6000 RPM)
    public static final String INTAKE1_MOTOR_NAME = "intake1";
    public static final String INTAKE2_MOTOR_NAME = "intake2";

    // Intake Directions & Powers
    public static final DcMotor.Direction INTAKE1_DIRECTION = DcMotor.Direction.REVERSE;
    public static final DcMotor.Direction INTAKE2_DIRECTION = DcMotor.Direction.REVERSE;
    public static final double INTAKE1_POWER = 1.0;
    public static final double INTAKE2_HOLD_POWER = 0.45;  // Draws ball up to ready position
    public static final double INTAKE2_FEED_POWER = 1.0;   // Pushes ball into shooter when firing
    // Limelight Pipeline & Timing
    public static final int APRILTAG_PIPELINE = 0;
    public static final int LIMELIGHT_POLL_RATE_HZ = 100;
    public static final long MAX_FRAME_AGE_MS = 250;

    // Physical Camera & Hive Geometry
    public static final double CAMERA_HEIGHT_IN = 14.45;
    public static final double MOUNT_ANGLE_DEG = 47.1;     // Calibrated for 62.6" diagonal at ty = -12.5 deg
    public static final double TARGET_HEIGHT_IN = 50.0;    // Height of the 4-tag row center
    public static final double TAG_SPACING_IN = 6.0;       // Center-to-center spacing between adjacent tags

    // Turret Servo Calibration
    public static final double SERVO_LEFT_180_POS = 0.04;
    public static final double SERVO_FORWARD_0_POS = 0.50;
    public static final double SERVO_RIGHT_180_POS = 0.96;
    public static final double POS_PER_DEGREE =
            (SERVO_RIGHT_180_POS - SERVO_FORWARD_0_POS) / 180.0;

    // Turret PD Control & Update Timing
    public static final double TURN_SIGN = 1.0;
    public static final double AIM_KP = 0.12;
    public static final double AIM_KD = 0.04;
    public static final double MAX_STEP_PER_UPDATE = 0.008;
    public static final long SERVO_UPDATE_INTERVAL_MS = 40;

    // Error Tolerances
    public static final double DEADBAND_DEG = 1.2;
    public static final double AIM_TOLERANCE_DEG = 1.5;

    // Dual 6000 RPM Shooter Motor Specs (28.0 ticks/rev)
    public static final DcMotor.Direction SHOOTER_MAIN_DIRECTION = DcMotor.Direction.REVERSE;
    public static final DcMotor.Direction SHOOTER_TOP_DIRECTION = DcMotor.Direction.FORWARD;
    public static final double SHOOTER_TICKS_PER_REV = 28.0;

    // Main Flywheel PIDF Gains
    public static final double MAIN_SHOOTER_P = 8.0;
    public static final double MAIN_SHOOTER_I = 0.0;
    public static final double MAIN_SHOOTER_D = 0.0;
    public static final double MAIN_SHOOTER_F = 14.37;

    // Top / Anti-Backspin Roller PIDF Gains
    public static final double TOP_SHOOTER_P = 8.0;
    public static final double TOP_SHOOTER_I = 0.0;
    public static final double TOP_SHOOTER_D = 0.0;
    public static final double TOP_SHOOTER_F = 15.81;

    // Spin Control: 72 mm flywheel (1:1) vs. 17 mm roller (3:1 overdrive)
    // Matched surface speed ratio = 72 / (17 * 3) = 1.412
    public static final double TOP_ROLLER_RPM_RATIO = 1.412;
    public static final double TOP_ROLLER_RPM_OFFSET = 0.0;

    // Distance-to-RPM Curve (Main flywheel capped at 3800 RPM so top motor stays <= 5365 RPM)
    public static final double BASE_SHOOTER_RPM = 2200.0;
    public static final double SHOOTER_RPM_PER_INCH = 18.0;
    public static final double MIN_SHOOTER_RPM = 1800.0;
    public static final double MAX_SHOOTER_RPM = 3800.0;
    public static final double SHOOTER_RPM_TOLERANCE = 75.0;
}
