package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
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
        shooterMain = hardwareMap.get(DcMotorEx.class, RobotConstants.SHOOTER_MAIN_MOTOR_NAME);
        shooterMain.setDirection(RobotConstants.SHOOTER_MAIN_DIRECTION);
        shooterMain.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooterMain.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER, RobotConstants.AUTO_MAIN_FLYWHEEL_PIDF);
        shooterMain.setVelocity(0);

        shooterTop = hardwareMap.get(DcMotorEx.class, RobotConstants.SHOOTER_TOP_MOTOR_NAME);
        shooterTop.setDirection(RobotConstants.SHOOTER_TOP_DIRECTION);
        shooterTop.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooterTop.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER, RobotConstants.AUTO_TOP_FLYWHEEL_PIDF);
        shooterTop.setVelocity(0);

        intake1 = hardwareMap.get(DcMotorEx.class, RobotConstants.INTAKE1_MOTOR_NAME);
        intake1.setDirection(RobotConstants.INTAKE1_DIRECTION);

        intake2 = hardwareMap.get(DcMotor.class, RobotConstants.INTAKE2_MOTOR_NAME);
        intake2.setDirection(RobotConstants.INTAKE2_DIRECTION);

        turretS = hardwareMap.get(Servo.class, RobotConstants.TURRET_SERVO_NAME);
        turretS.setPosition(RobotConstants.SERVO_FORWARD_0_POS);

        flower = hardwareMap.get(Servo.class, RobotConstants.FLOWER_SERVO_NAME);
        flower.setPosition(RobotConstants.AUTO_FLOWER_UP_POSITION);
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
        intake1.setPower(RobotConstants.AUTO_INTAKE_POWER);
        intake2.setPower(0);
    }
    public void shoot(){
        intake1.setPower(RobotConstants.AUTO_INTAKE_POWER);
        intake2.setPower(RobotConstants.AUTO_INTAKE_POWER);
    }
    public void raiseFlower() {
        flower.setPosition(RobotConstants.AUTO_FLOWER_UP_POSITION);
    }
    public void lowerFlower() {
        flower.setPosition(RobotConstants.AUTO_FLOWER_DOWN_POSITION);
    }

    public void setTurretPosition(double position) {
        turretS.setPosition(position);
        turretSPos = position;
    }
}
