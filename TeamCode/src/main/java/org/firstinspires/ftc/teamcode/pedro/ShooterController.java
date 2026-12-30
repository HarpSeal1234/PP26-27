package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

public class ShooterController {
    private final DcMotorEx mainMotor;
    private final DcMotorEx secondMotor;
    private final Servo hood;

    private final VoltageSensor battery;
    private double targetTicks;
    private double mainTicks;
    private double secondTicks;
    private double power;
    private double volts;
    private double kV = 0.005000; // Volts per tick/s for the shared 1:1 shaft
    private double kP = 0.002000;
    private double kS = KpShooter.DEFAULT_MAIN_KS;

    public ShooterController(HardwareMap hardwareMap) {
        mainMotor = hardwareMap.get(DcMotorEx.class, RobotConstants.SHOOTER_MAIN_MOTOR_NAME);
        secondMotor = hardwareMap.get(DcMotorEx.class, RobotConstants.SHOOTER_TOP_MOTOR_NAME);
        hood = hardwareMap.get(Servo.class, RobotConstants.HOOD_SERVO_NAME);
        battery = hardwareMap.voltageSensor.iterator().next();
        configureMotor(mainMotor, RobotConstants.SHOOTER_MAIN_DIRECTION);
        configureMotor(secondMotor, RobotConstants.SHOOTER_TOP_DIRECTION);
    }

    /** The hood stays uncommanded until the OpMode supplies a position. */
    public void setHoodPosition(double position) {
        if (Double.isFinite(position)) {
            hood.setPosition(clamp(position, 0.0, 1.0));
        }
    }

    private static void configureMotor(DcMotorEx motor, DcMotor.Direction direction) {
        motor.setPower(0);
        motor.setDirection(direction);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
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

    /** Call each OpMode loop so power follows changes in shaft speed and battery voltage. */
    public void setTargetRpm(double rpm) {
        updateTicksPerSecond(rpmToTicksPerSec(rpm));
    }

    void updateTicksPerSecond(double ticks) {
        targetTicks = Double.isFinite(ticks)
                ? clamp(ticks, 0, rpmToTicksPerSec(RobotConstants.MAX_SHOOTER_RPM)) : 0;
        if (targetTicks == 0) stop();
        mainTicks = mainMotor.getVelocity();
        volts = battery.getVoltage();
        if (targetTicks > 0) {
            double command = Double.isFinite(mainTicks) && validVoltage()
                    ? KpFlywheelController.calculatePower(targetTicks, mainTicks, kV, kP, kS, volts)
                    : 0;
            setPower(command);
        }
        // The second encoder is diagnostic only, never part of the control loop.
        secondTicks = secondMotor.getVelocity();
    }

    boolean validVoltage() {
        return Double.isFinite(volts) && volts >= 7 && volts <= 16;
    }

    private void setPower(double command) {
        power = command;
        mainMotor.setPower(command);
        secondMotor.setPower(command);
    }

    public double setVelocityForDistance(double diagonalDistanceIn) {
        setTargetRpm(calculateTargetRpm(diagonalDistanceIn));
        return getTargetRpm();
    }

    public void stop() {
        targetTicks = 0;
        setPower(0);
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
        return targetTicks > 0 && validVoltage()
                && Math.abs(mainTicks - targetTicks) <= rpmToTicksPerSec(RobotConstants.SHOOTER_RPM_TOLERANCE);
    }

    enum Gain { KV, KP, KS }

    void adjust(Gain gain, double delta) {
        switch (gain) {
            case KV: kV = Math.max(0, kV + delta); break;
            case KP: kP = Math.max(0, kP + delta); break;
            case KS: kS = Math.max(0, kS + delta); break;
        }
    }

    double getKV() { return kV; }
    double getKP() { return kP; }
    double getKS() { return kS; }
    double getPower() { return power; }
    double getVoltage() { return volts; }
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
