package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

@TeleOp(name = "newR r1", group = "BIOBUZZ")
public class biobuzz2Test_r1 extends LinearOpMode {
    public DcMotorEx flywheel1 = null;
    public DcMotorEx flywheel2 = null;
    double flywheelVelocity = 0;
    public DcMotorEx intake1 = null;
    public DcMotor intake2 = null;
    @Override
    public void runOpMode() {
        flywheel1 = hardwareMap.get(DcMotorEx.class, "shooterMain");
        flywheel1.setDirection(DcMotorEx.Direction.FORWARD);
        flywheel1.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        flywheel2 = hardwareMap.get(DcMotorEx.class, "shooterTop");
        flywheel2.setDirection(DcMotorEx.Direction.REVERSE);
        flywheel2.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        intake1 = hardwareMap.get(DcMotorEx.class, "intake1");
        intake2 = hardwareMap.get(DcMotor.class, "intake2");

        intake1.setDirection(DcMotorEx.Direction.REVERSE);
        intake2.setDirection(DcMotor.Direction.REVERSE);

        intake1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intake2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        intake1.setPower(0);
        intake2.setPower(0);

        waitForStart();

        while (opModeIsActive()) {
            if (gamepad1.dpad_up) {
                flywheelVelocity = flywheelVelocity + 0.1;
            } else if (gamepad1.dpad_down) {
                flywheelVelocity = flywheelVelocity - 0.1;
            } else if (gamepad1.dpad_right) {
                flywheelVelocity = 0;
            } else if (gamepad1.dpad_left) {
                flywheelVelocity = 800;
            }
            if(gamepad1.right_bumper){
                intake1.setPower(0.9);
                intake2.setPower(0);
            } else if (gamepad1.a) {
                intake1.setPower(0.9);
                intake2.setPower(0.8);
            }


            flywheel1.setVelocity(flywheelVelocity);
            flywheel2.setVelocity(flywheelVelocity);

            telemetry.addData("velocity", flywheelVelocity);
            telemetry.update();
        }
    }
}
