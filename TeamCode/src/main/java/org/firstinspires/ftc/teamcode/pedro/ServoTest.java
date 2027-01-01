package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

@TeleOp(name = "Servo Tuner", group="Tuning")
public class ServoTest extends LinearOpMode {
    private Servo blocker;
    private Servo flower;
    private Servo hood;

    @Override
    public void runOpMode() {
        blocker = hardwareMap.get(Servo.class, "blocker");
        flower = hardwareMap.get(Servo.class, "flower");
        hood = hardwareMap.get(Servo.class, RobotConstants.HOOD_SERVO_NAME);
        float hoodPos = 0.5f;
        float blockerPos = 0.5f;
        float flowerPos = 0.5f;
        blocker.setPosition(blockerPos);
        flower.setPosition(flowerPos);
        hood.setPosition(hoodPos);
        telemetry.addData("Hood (D-pad up/down)", "%.2f", hoodPos);
        telemetry.update();
        waitForStart();

        boolean blockerHeld = false;
        boolean flowerHeld = false;
        boolean hoodHeld = false;
        while (opModeIsActive()) {
            boolean a = gamepad1.a;
            boolean y = gamepad1.y;
            boolean x = gamepad1.x;
            boolean b = gamepad1.b;
            boolean up = gamepad1.dpad_up;
            boolean down = gamepad1.dpad_down;

            if (!blockerHeld && a != y) {
                blockerPos = Range.clip(blockerPos + (a ? 0.01f : -0.01f), 0.0f, 1.0f);
                blocker.setPosition(blockerPos);
            }
            if (!flowerHeld && x != b) {
                flowerPos = Range.clip(flowerPos + (x ? 0.01f : -0.01f), 0.0f, 1.0f);
                flower.setPosition(flowerPos);
            }
            if (!hoodHeld && up != down) {
                hoodPos = Range.clip(hoodPos + (up ? 0.01f : -0.01f), 0.0f, 1.0f);
                hood.setPosition(hoodPos);
            }
            hoodHeld = up || down;
            blockerHeld = a || y;
            flowerHeld = x || b;

            telemetry.addData("Hood (D-pad up/down)", "%.2f", hoodPos);
            telemetry.addData("Blocker (A+/Y-)", "%.2f", blockerPos);
            telemetry.addData("Flower (X+/B-)", "%.2f", flowerPos);
            telemetry.update();
            sleep(20);
        }
    }

}
