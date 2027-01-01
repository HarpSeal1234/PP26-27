package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp(name = "newR", group = "BIOBUZZ")
public class biobuzz2Test extends LinearOpMode {
//    public DcMotorEx flywheel1 = null;
//    public DcMotorEx flywheel2 = null;
    double flywheelVelocity = 0;
    public Servo hood = null;

    private boolean lastA = false;
    private boolean lastB = false;

    @Override
    public void runOpMode() {
//        flywheel1 = hardwareMap.get(DcMotorEx.class, "flywheel1");
//        flywheel1.setDirection(DcMotorEx.Direction.FORWARD);
//        flywheel1.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
//
//        flywheel2 = hardwareMap.get(DcMotorEx.class, "flywheel2");
//        flywheel2.setDirection(DcMotorEx.Direction.REVERSE);
//        flywheel2.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        hood = hardwareMap.get(Servo.class, "hood");
        hood.setPosition(0.5);
        double hoodPos = 0.5;

        waitForStart();

        while (opModeIsActive()) {
         /*   if (gamepad1.dpad_up) {
                flywheelVelocity = flywheelVelocity + 0.1;
//                flywheelVelocity = 200;
            } else if (gamepad1.dpad_down) {
                flywheelVelocity = flywheelVelocity - 0.1;
            } else if (gamepad1.dpad_right) {
                flywheelVelocity = 0;
            }

//            flywheel1.setVelocity(flywheelVelocity);
            flywheel2.setVelocity(flywheelVelocity);*/

            boolean currentA = gamepad1.a;
            boolean currentB = gamepad1.b;

            if (currentA && !lastA) {
                hoodPos += 0.01;
            } else if (currentB && !lastB) {
                hoodPos -= 0.01;
            }
            lastA = currentA;
            lastB = currentB;

            hood.setPosition(hoodPos);

            telemetry.addData("hood", hoodPos);
            telemetry.update();
        }
    }
}
