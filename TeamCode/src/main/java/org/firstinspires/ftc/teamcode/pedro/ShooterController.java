package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

public class ShooterController {
    private final DcMotorEx mainMotor;
    private final DcMotorEx secondMotor;
    private final HardwareMap hardwareMap;
    private Servo hood;

    private final VoltageSensor battery;
    private double targetTicks;
    private double mainTicks;
    private double secondTicks;
    private double volts;

    public ShooterController(HardwareMap hardwareMap) {
        mainMotor = hardwareMap.get(DcMotorEx.class, RobotConstants.SHOOTER_MAIN_MOTOR_NAME);
        secondMotor = hardwareMap.get(DcMotorEx.class, RobotConstants.SHOOTER_TOP_MOTOR_NAME);
        this.hardwareMap = hardwareMap;
        battery = hardwareMap.voltageSensor.iterator().next();
        configureMotor(mainMotor, RobotConstants.SHOOTER_MAIN_DIRECTION);
        configureMotor(secondMotor, RobotConstants.SHOOTER_TOP_DIRECTION);
    }

    /** The hood stays uncommanded until the OpMode supplies a position. */
    public void setHoodPosition(double position) {
        if (Double.isFinite(position)) {
            if (hood == null) hood = hardwareMap.get(Servo.class, RobotConstants.HOOD_SERVO_NAME);
            hood.setPosition(clamp(position, 0.0, 1.0));
        }
    }

    private static void configureMotor(DcMotorEx motor, DcMotor.Direction direction) {
        motor.setPower(0);
        motor.setDirection(direction);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        // Keep each port's configured REV velocity coefficients unless explicitly tuning.
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motor.setVelocity(0);
    }

    PIDFCoefficients getMainPidf() {
        return mainMotor.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    PIDFCoefficients getTopPidf() {
        return secondMotor.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    void setVelocityPidf(PIDFCoefficients main, PIDFCoefficients top) {
        mainMotor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, main);
        secondMotor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, top);
    }

    /** Computes flywheel target RPM from diagonal distance (inches). */
    public double calculateTargetRpm(double diagonalDistanceIn) {
        if (diagonalDistanceIn <= 0.0) {
            return RobotConstants.BASE_SHOOTER_RPM;
        }
        double rawRpm = RobotConstants.BASE_SHOOTER_RPM
                + (RobotConstants.SHOOTER_RPM_PER_INCH * diagonalDistanceIn);
        return clamp(rawRpm, RobotConstants.MIN_SHOOTER_RPM, RobotConstants.MAX_SHOOTER_RPM);
    }

    /** Set a shared shaft target. Each REV motor port regulates its own velocity. */
    public void setTargetRpm(double rpm) {
        updateTicksPerSecond(rpmToTicksPerSec(rpm));
    }

    void updateTicksPerSecond(double ticks) {
        targetTicks = Double.isFinite(ticks)
                ? clamp(ticks, 0, rpmToTicksPerSec(RobotConstants.MAX_SHOOTER_RPM)) : 0;
        volts = battery.getVoltage();
        if (!validVoltage()) targetTicks = 0;
        setVelocity(targetTicks);
        refreshFeedback();
    }

    /** Autonomous commands set the target once and poll both encoders until ready. */
    void refreshFeedback() {
        mainTicks = mainMotor.getVelocity();
        secondTicks = secondMotor.getVelocity();
    }

    private void setVelocity(double ticksPerSecond) {
        mainMotor.setVelocity(ticksPerSecond);
        secondMotor.setVelocity(ticksPerSecond);
    }

    boolean validVoltage() {
        return Double.isFinite(volts) && volts >= 7 && volts <= 16;
    }

    public double setVelocityForDistance(double diagonalDistanceIn) {
        setTargetRpm(calculateTargetRpm(diagonalDistanceIn));
        return getTargetRpm();
    }

    public void stop() {
        targetTicks = 0;
        setVelocity(0);
    }

    public double getTargetRpm() {
        return ticksPerSecToRpm(targetTicks);
    }

    public double getCurrentMainRpm() {
        return ticksPerSecToRpm(mainMotor.getVelocity());
    }

    public double getCurrentSecondRpm() {
        return ticksPerSecToRpm(secondMotor.getVelocity());
    }

    public boolean isAtSpeed() {
        double tolerance = rpmToTicksPerSec(RobotConstants.SHOOTER_RPM_TOLERANCE);
        return targetTicks > 0 && validVoltage()
                && Math.abs(mainTicks - targetTicks) <= tolerance
                && Math.abs(secondTicks - targetTicks) <= tolerance;
    }

    double getVoltage() { return volts; }
    double getTargetTicks() { return targetTicks; }
    double getMainTicks() { return mainTicks; }
    double getSecondTicks() { return secondTicks; }
    double getMainAmps() { return mainMotor.getCurrent(CurrentUnit.AMPS); }
    double getSecondAmps() { return secondMotor.getCurrent(CurrentUnit.AMPS); }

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
