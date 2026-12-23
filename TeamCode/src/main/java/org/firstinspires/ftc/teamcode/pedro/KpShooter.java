package org.firstinspires.ftc.teamcode.pedro;

import static org.firstinspires.ftc.teamcode.pedro.OrcaConstants.FLOWER_DOWN;
import static org.firstinspires.ftc.teamcode.pedro.OrcaConstants.FLOWER_UP;
import static org.firstinspires.ftc.teamcode.pedro.OrcaConstants.INTAKE_POWER;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import java.util.Iterator;

public class KpShooter {
    public static final double DEFAULT_MAIN_KV = 0.005375;
    public static final double DEFAULT_MAIN_KP = 0.000600;
    public static final double DEFAULT_MAIN_KS = 0.2;

    public static final double DEFAULT_BACK_KV = 0.00575;
    public static final double DEFAULT_BACK_KP = 0.0002;
    public static final double DEFAULT_BACK_KS = 0.15;

    // Matches UpdatedTeleOp_Cam gamepad2.dpad_left preset
    public static final double DEFAULT_MAIN_VELOCITY = 980.0;
    public static final double DEFAULT_TOP_VELOCITY = 1050.0;

    public DcMotorEx shooterMain;
    public DcMotorEx shooterTop;
    public Servo flower;
    public Servo turretS;
    public DcMotorEx intake1;
    public DcMotor intake2;
    public double turretSPos = RobotConstants.SERVO_FORWARD_0_POS;

    private final VoltageSensor battery;
    private final double mainKV;
    private final double mainKP;
    private final double mainKS;
    private final double backKV;
    private final double backKP;
    private final double backKS;

    private double targetMainVelocity = 0.0;
    private double targetTopVelocity = 0.0;
    private double lastBatteryVoltage = 12.0;
    private double lastMainOutputVoltage = 0.0;
    private double lastTopOutputVoltage = 0.0;
    private double lastMainPower = 0.0;
    private double lastTopPower = 0.0;

    public KpShooter(HardwareMap hardwareMap) {
        this(
                hardwareMap,
                DEFAULT_MAIN_KV, DEFAULT_MAIN_KP, DEFAULT_MAIN_KS,
                DEFAULT_BACK_KV, DEFAULT_BACK_KP, DEFAULT_BACK_KS
        );
    }

    public KpShooter(
            HardwareMap hardwareMap,
            double mainKV, double mainKP, double mainKS,
            double backKV, double backKP, double backKS) {
        this.mainKV = mainKV;
        this.mainKP = mainKP;
        this.mainKS = mainKS;
        this.backKV = backKV;
        this.backKP = backKP;
        this.backKS = backKS;

        shooterMain = hardwareMap.get(DcMotorEx.class, "shooterMain");
        shooterMain.setDirection(DcMotorEx.Direction.REVERSE);
        shooterMain.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooterMain.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooterMain.setPower(0);

        shooterTop = hardwareMap.get(DcMotorEx.class, "shooterTop");
        shooterTop.setDirection(DcMotorSimple.Direction.FORWARD);
        shooterTop.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooterTop.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooterTop.setPower(0);

        intake1 = hardwareMap.get(DcMotorEx.class, "intake1");
        intake1.setDirection(DcMotorEx.Direction.REVERSE);
        intake1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intake1.setPower(0);

        intake2 = hardwareMap.get(DcMotor.class, "intake2");
        intake2.setDirection(DcMotor.Direction.REVERSE);
        intake2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intake2.setPower(0);

        turretS = hardwareMap.get(Servo.class, "turretS");
        turretS.setPosition(turretSPos);

        flower = hardwareMap.get(Servo.class, "flower");
        flower.setPosition(FLOWER_UP);

        Iterator<VoltageSensor> voltageSensors = hardwareMap.voltageSensor.iterator();
        battery = voltageSensors.hasNext() ? voltageSensors.next() : null;
        lastBatteryVoltage = readBatteryVoltage();
    }

    private double readBatteryVoltage() {
        double voltage = (battery != null) ? battery.getVoltage() : 12.0;
        if (!Double.isFinite(voltage) || voltage < 1.0) {
            return 12.0;
        }
        return voltage;
    }

    public void update() {
        lastBatteryVoltage = readBatteryVoltage();

        double mainActualVelocity = shooterMain.getVelocity();
        double topActualVelocity = shooterTop.getVelocity();

        lastMainOutputVoltage = KpFlywheelController.calculateOutputVoltage(
                targetMainVelocity,
                mainActualVelocity,
                mainKV,
                mainKP,
                mainKS
        );
        lastTopOutputVoltage = KpFlywheelController.calculateOutputVoltage(
                targetTopVelocity,
                topActualVelocity,
                backKV,
                backKP,
                backKS
        );

        lastMainPower = KpFlywheelController.calculatePower(
                targetMainVelocity,
                mainActualVelocity,
                mainKV,
                mainKP,
                mainKS,
                lastBatteryVoltage
        );
        lastTopPower = KpFlywheelController.calculatePower(
                targetTopVelocity,
                topActualVelocity,
                backKV,
                backKP,
                backKS,
                lastBatteryVoltage
        );

        shooterMain.setPower(lastMainPower);
        shooterTop.setPower(lastTopPower);
    }

    public void setMainVelocity(double velocity) {
        targetMainVelocity = Math.max(0.0, velocity);
        update();
    }

    public void setTopVelocity(double velocity) {
        targetTopVelocity = Math.max(0.0, velocity);
        update();
    }

    public void setVelocities(double mainVelocity, double topVelocity) {
        targetMainVelocity = Math.max(0.0, mainVelocity);
        targetTopVelocity = Math.max(0.0, topVelocity);
        update();
    }

    public void spinUp() {
        setVelocities(DEFAULT_MAIN_VELOCITY, DEFAULT_TOP_VELOCITY);
    }

    public void stopFlywheels() {
        targetMainVelocity = 0.0;
        targetTopVelocity = 0.0;
        lastMainOutputVoltage = 0.0;
        lastTopOutputVoltage = 0.0;
        lastMainPower = 0.0;
        lastTopPower = 0.0;
        shooterMain.setPower(0);
        shooterTop.setPower(0);
    }

    public void stopAll() {
        stopFlywheels();
        intake1.setPower(0);
        intake2.setPower(0);
    }

    public void intakeOn() {
        intake1.setPower(INTAKE_POWER);
        intake2.setPower(0);
    }

    public void shoot() {
        intake1.setPower(INTAKE_POWER);
        intake2.setPower(INTAKE_POWER);
    }

    public void raiseFlower() {
        flower.setPosition(FLOWER_UP);
    }

    public void lowerFlower() {
        flower.setPosition(FLOWER_DOWN);
    }

    public void setTurretPosition(double position) {
        turretS.setPosition(position);
        turretSPos = position;
    }

    public double getTargetMainVelocity() {
        return targetMainVelocity;
    }

    public double getTargetTopVelocity() {
        return targetTopVelocity;
    }

    public double getMainVelocity() {
        return shooterMain.getVelocity();
    }

    public double getTopVelocity() {
        return shooterTop.getVelocity();
    }

    public double getLastBatteryVoltage() {
        return lastBatteryVoltage;
    }

    public double getLastMainOutputVoltage() {
        return lastMainOutputVoltage;
    }

    public double getLastTopOutputVoltage() {
        return lastTopOutputVoltage;
    }

    public double getLastMainPower() {
        return lastMainPower;
    }

    public double getLastTopPower() {
        return lastTopPower;
    }
}
