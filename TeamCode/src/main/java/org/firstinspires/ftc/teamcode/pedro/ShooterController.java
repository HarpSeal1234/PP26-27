package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class ShooterController {
    private final DcMotorEx mainRoller;
    private final DcMotorEx topRoller;

    private double targetMainRpm = 0.0;
    private double targetTopRpm = 0.0;

    public ShooterController(HardwareMap hardwareMap) {
        this.mainRoller = hardwareMap.get(DcMotorEx.class, RobotConstants.SHOOTER_MAIN_MOTOR_NAME);
        this.topRoller = hardwareMap.get(DcMotorEx.class, RobotConstants.SHOOTER_TOP_MOTOR_NAME);

        configureMotor(mainRoller, RobotConstants.SHOOTER_MAIN_DIRECTION,
                RobotConstants.MAIN_SHOOTER_P, RobotConstants.MAIN_SHOOTER_I,
                RobotConstants.MAIN_SHOOTER_D, RobotConstants.MAIN_SHOOTER_F);

        configureMotor(topRoller, RobotConstants.SHOOTER_TOP_DIRECTION,
                RobotConstants.TOP_SHOOTER_P, RobotConstants.TOP_SHOOTER_I,
                RobotConstants.TOP_SHOOTER_D, RobotConstants.TOP_SHOOTER_F);
    }

    private static void configureMotor(DcMotorEx motor, DcMotor.Direction direction,
                                       double kP, double kI, double kD, double kF) {
        motor.setDirection(direction);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motor.setVelocityPIDFCoefficients(kP, kI, kD, kF);
    }

    /** Computes main flywheel target RPM from diagonal distance (inches). */
    public double calculateMainTargetRpm(double diagonalDistanceIn) {
        if (diagonalDistanceIn <= 0.0) {
            return RobotConstants.BASE_SHOOTER_RPM;
        }
        double rawRpm = RobotConstants.BASE_SHOOTER_RPM
                + (RobotConstants.SHOOTER_RPM_PER_INCH * diagonalDistanceIn);
        return clamp(rawRpm, RobotConstants.MIN_SHOOTER_RPM, RobotConstants.MAX_SHOOTER_RPM);
    }

    /** Computes top anti-backspin roller RPM from the main flywheel RPM. */
    public double calculateTopTargetRpm(double mainRpm) {
        if (mainRpm <= 0.0) {
            return 0.0;
        }
        double rawTopRpm = (mainRpm * RobotConstants.TOP_ROLLER_RPM_RATIO)
                + RobotConstants.TOP_ROLLER_RPM_OFFSET;
        return clamp(rawTopRpm, RobotConstants.MIN_SHOOTER_RPM, RobotConstants.MAX_SHOOTER_RPM);
    }

    /** Commands both rollers using the configured spin ratio/offset. */
    public void setTargetMainRpm(double mainRpm) {
        double clampedMain = clamp(mainRpm, 0.0, RobotConstants.MAX_SHOOTER_RPM);
        double clampedTop = (clampedMain > 0.0) ? calculateTopTargetRpm(clampedMain) : 0.0;
        setIndependentTargetRpms(clampedMain, clampedTop);
    }

    /** Commands each roller to an explicit target RPM. */
    public void setIndependentTargetRpms(double mainRpm, double topRpm) {
        this.targetMainRpm = clamp(mainRpm, 0.0, RobotConstants.MAX_SHOOTER_RPM);
        this.targetTopRpm = clamp(topRpm, 0.0, RobotConstants.MAX_SHOOTER_RPM);

        mainRoller.setVelocity(rpmToTicksPerSec(this.targetMainRpm));
        topRoller.setVelocity(rpmToTicksPerSec(this.targetTopRpm));
    }

    /** Convenience method for Autonomous/TeleOp: sets both rollers directly from diagonal distance. */
    public double setVelocityForDistance(double diagonalDistanceIn) {
        double mainRpm = calculateMainTargetRpm(diagonalDistanceIn);
        setTargetMainRpm(mainRpm);
        return mainRpm;
    }

    public void stop() {
        this.targetMainRpm = 0.0;
        this.targetTopRpm = 0.0;
        mainRoller.setVelocity(0.0);
        topRoller.setVelocity(0.0);
    }

    public double getTargetMainRpm() {
        return targetMainRpm;
    }

    public double getTargetTopRpm() {
        return targetTopRpm;
    }

    public double getCurrentMainRpm() {
        return ticksPerSecToRpm(mainRoller.getVelocity());
    }

    public double getCurrentTopRpm() {
        return ticksPerSecToRpm(topRoller.getVelocity());
    }

    /** True only when BOTH rollers are within tolerance of their target RPMs. */
    public boolean isAtSpeed() {
        boolean mainReady = targetMainRpm > 0.0
                && Math.abs(getCurrentMainRpm() - targetMainRpm) <= RobotConstants.SHOOTER_RPM_TOLERANCE;
        boolean topReady = targetTopRpm > 0.0
                && Math.abs(getCurrentTopRpm() - targetTopRpm) <= RobotConstants.SHOOTER_RPM_TOLERANCE;
        return mainReady && topReady;
    }

    private static double rpmToTicksPerSec(double rpm) {
        return (rpm * RobotConstants.SHOOTER_TICKS_PER_REV) / 60.0;
    }

    private static double ticksPerSecToRpm(double ticksPerSec) {
        return (ticksPerSec * 60.0) / RobotConstants.SHOOTER_TICKS_PER_REV;
    }

    private static double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }
}
