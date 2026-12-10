package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class IntakeController {
    private final DcMotorEx intake1;
    private final DcMotorEx intake2;


    public IntakeController(HardwareMap hardwareMap) {
        this.intake1 = hardwareMap.get(DcMotorEx.class, RobotConstants.INTAKE1_MOTOR_NAME);
        this.intake2 = hardwareMap.get(DcMotorEx.class, RobotConstants.INTAKE2_MOTOR_NAME);

        this.intake1.setDirection(RobotConstants.INTAKE1_DIRECTION);
        this.intake2.setDirection(RobotConstants.INTAKE2_DIRECTION);

        this.intake1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        this.intake2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        this.intake1.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        this.intake2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    /** Intake mode: runs intake1 only; intake2 stays stopped (BRAKE) so it never blocks shooter spin-up. */
    public void intakeIn() {
        intake1.setPower(RobotConstants.INTAKE1_POWER);
        intake2.setPower(0.0);
    }

    /** Reverses both intake stages to clear a jam or eject a ball. */
    public void eject() {
        intake1.setPower(-RobotConstants.INTAKE1_POWER);
        intake2.setPower(-RobotConstants.INTAKE2_FEED_POWER);
    }

    /** Shoot trigger: runs BOTH intake1 and intake2 to feed all balls into the spinning shooter. */
    public void feedToShoot() {
        intake1.setPower(RobotConstants.INTAKE1_POWER);
        intake2.setPower(RobotConstants.INTAKE2_FEED_POWER);
    }

    public void stop() {
        intake1.setPower(0.0);
        intake2.setPower(0.0);
    }
}
