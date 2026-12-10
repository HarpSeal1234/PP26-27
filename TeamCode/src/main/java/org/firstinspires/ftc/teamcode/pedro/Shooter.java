package org.firstinspires.ftc.teamcode.pedro;

import static org.firstinspires.ftc.teamcode.pedro.OrcaConstants.FLOWER_DOWN;
import static org.firstinspires.ftc.teamcode.pedro.OrcaConstants.FLOWER_UP;
import static org.firstinspires.ftc.teamcode.pedro.OrcaConstants.INTAKE_POWER;
import static org.firstinspires.ftc.teamcode.pedro.OrcaConstants.flywheel2PIDF;
import static org.firstinspires.ftc.teamcode.pedro.OrcaConstants.flywheelPIDF;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class Shooter {
    public DcMotorEx shooterMain;
    public DcMotorEx shooterTop;
    public Servo flower;
    public Servo turretS;
    public DcMotorEx intake1;
    public DcMotor intake2;
    double turretSPos;

    public Shooter(HardwareMap hardwareMap) {
        shooterMain = hardwareMap.get(DcMotorEx.class, "shooterMain");
        shooterMain.setDirection(DcMotorEx.Direction.REVERSE);
        shooterMain.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,flywheelPIDF);
        shooterMain.setVelocity(0);

        shooterTop = hardwareMap.get(DcMotorEx.class, "shooterTop");
        shooterTop.setDirection(DcMotorSimple.Direction.FORWARD);
        shooterTop.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,flywheel2PIDF);
        shooterTop.setVelocity(0);

        intake1 = hardwareMap.get(DcMotorEx.class,"intake1");
        intake1.setDirection(DcMotorEx.Direction.REVERSE);

        intake2 = hardwareMap.get(DcMotor.class,"intake2");
        intake2.setDirection(DcMotor.Direction.REVERSE);

        turretS = hardwareMap.get(Servo.class,"turretS");
        turretS.setPosition(0.5);

        flower = hardwareMap.get(Servo.class,"flower");
        flower.setPosition(FLOWER_UP);
    }

    public void setMainVelocity(double velocity) {
        shooterMain.setVelocity(velocity);
    }
    public void setTopVelocity(double velocity) {
        shooterTop.setVelocity(velocity);
    }
    public void spinUp(){
        shooterMain.setVelocity(1000);
        shooterTop.setVelocity(1200);
    }
    public void stopFlywheels() {
        shooterMain.setVelocity(0);
        shooterTop.setVelocity(0);
    }
    public void intakeOn() {
        intake1.setPower(INTAKE_POWER);
        intake2.setPower(0);
    }
    public void shoot(){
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
}
