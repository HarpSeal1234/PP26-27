package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class Shooter {
    final ShooterController flywheel;
    public Servo flower;
    public Servo turretS;
    public DcMotorEx intake1;
    public DcMotor intake2;
    double turretSPos;

    public Shooter(HardwareMap hardwareMap) {
        flywheel = new ShooterController(hardwareMap);

        intake1 = hardwareMap.get(DcMotorEx.class, RobotConstants.INTAKE1_MOTOR_NAME);
        intake1.setDirection(RobotConstants.INTAKE1_DIRECTION);

        intake2 = hardwareMap.get(DcMotor.class, RobotConstants.INTAKE2_MOTOR_NAME);
        intake2.setDirection(RobotConstants.INTAKE2_DIRECTION);

        turretS = hardwareMap.get(Servo.class, RobotConstants.TURRET_SERVO_NAME);
        setTurretPosition(RobotConstants.SERVO_FORWARD_0_POS);

        flower = hardwareMap.get(Servo.class, RobotConstants.FLOWER_SERVO_NAME);
        flower.setPosition(RobotConstants.AUTO_FLOWER_UP_POSITION);
    }

    public void stopFlywheels() {
        flywheel.stop();
    }

    public void stopAll() {
        stopFlywheels();
        intake1.setPower(0);
        intake2.setPower(0);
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
