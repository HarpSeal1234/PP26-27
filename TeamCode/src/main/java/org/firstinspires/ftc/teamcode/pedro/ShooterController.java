package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.MotorControlAlgorithm;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

public class ShooterController {
    private final DcMotorEx mainMotor;
    private final DcMotorEx secondMotor;
    private final HardwareMap hardwareMap;
    private Servo hood;
    private double hoodCommand = Double.NaN;

    private final VoltageSensor battery;
    private double targetTicks;
    private double mainTicks;
    private double secondTicks;
    private double volts;
    static final double REFERENCE_VOLTS = 12.3;
    private PIDFCoefficients basePidf =
            new PIDFCoefficients(3.0, 0, 0, 13.9, MotorControlAlgorithm.PIDF);
    private double appliedVolts = Double.NaN;
    private double appliedF = Double.NaN;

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
            hoodCommand = clamp(position, 0.0, 1.0);
            hood.setPosition(hoodCommand);
        }
    }

    // Median hood settings in the three distance bands from the December 31 shot log.
    static double hoodForDistance(double inches) {
        if (!Double.isFinite(inches) || inches <= 0) return Double.NaN;
        if (inches <= 48.0) return 0.53;
        if (inches < 55.0) return 0.53 + 0.01 * (inches - 48.0) / 7.0;
        if (inches < 66.0) return 0.54 + 0.01 * (inches - 55.0) / 11.0;
        return 0.55;
    }

    void updateAutoHood(double inches) {
        updateHoodCommand(hoodForDistance(inches));
    }

    void updateHoodCommand(double position) {
        if (!Double.isFinite(position)) return;
        // Ignore sub-step camera jitter while retaining the last command on target loss.
        if (!Double.isFinite(hoodCommand) || Math.abs(position - hoodCommand) >= 0.001) {
            setHoodPosition(position);
        }
    }

    double getHoodCommand() { return hoodCommand; }

    private static void configureMotor(DcMotorEx motor, DcMotor.Direction direction) {
        motor.setPower(0);
        motor.setDirection(direction);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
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

    void setBasePidf(PIDFCoefficients gains) {
        basePidf = gains;
        appliedVolts = Double.NaN;
    }

    double getAppliedF() { return appliedF; }

    private void updateCompensation() {
        volts = battery.getVoltage();
        if (!validVoltage()) {
            if (targetTicks > 0) stop();
            appliedVolts = appliedF = Double.NaN;
            return;
        }
        // Avoid rewriting both hub ports for small sensor fluctuations.
        if (targetTicks == 0 || Math.abs(volts - appliedVolts) < 0.05) return;
        double f = basePidf.f * REFERENCE_VOLTS / volts;
        PIDFCoefficients gains = new PIDFCoefficients(basePidf.p, basePidf.i, basePidf.d,
                f, MotorControlAlgorithm.PIDF);
        setVelocityPidf(gains, gains);
        appliedF = f;
        appliedVolts = volts;
    }

    /** Input is already calibrated lens-to-cluster distance. See TeamCode/shot-calibration-2026-12-31.md. */
    static double targetTicksForDistance(double inches) {
        if (!Double.isFinite(inches) || inches <= 0) return 0;
        double distance = clamp(inches, 46.9, 75.5);
        double ticks = 1213.0 + 4.16 * distance;
        return 10.0 * Math.round(ticks / 10.0);
    }

    public double calculateTargetRpm(double diagonalDistanceIn) {
        double ticks = targetTicksForDistance(diagonalDistanceIn);
        return ticks > 0 ? ticksPerSecToRpm(ticks) : RobotConstants.BASE_SHOOTER_RPM;
    }

    /** Set a shared shaft target. Each REV motor port regulates its own velocity. */
    public void setTargetRpm(double rpm) {
        updateTicksPerSecond(rpmToTicksPerSec(rpm));
    }

    void updateTicksPerSecond(double ticks) {
        targetTicks = Double.isFinite(ticks)
                ? clamp(ticks, 0, rpmToTicksPerSec(RobotConstants.MAX_SHOOTER_RPM)) : 0;
        updateCompensation();
        setVelocity(targetTicks);
        readEncoders();
    }

    /** Autonomous commands set the target once and poll both encoders until ready. */
    void refreshFeedback() {
        updateCompensation();
        readEncoders();
    }

    private void readEncoders() {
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
        updateAutoHood(diagonalDistanceIn);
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
