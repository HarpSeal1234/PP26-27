
package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;

@TeleOp(name = "Flywheel Tuner", group = "Tuning")
public class FlywheelTuner extends LinearOpMode {

    private DcMotorEx shooter;

    // Controller gains
    private double kV = 0.0;
    private double kP = 0.0;

    // Target velocity in encoder ticks/second
    private double targetVelocity = 1000;

    private boolean enabled = false;

    private VoltageSensor battery;

    @Override
    public void runOpMode() {

        // ==========================================
        // HARDWARE OPTION 1: SHOOTER MAIN
        // ==========================================

        shooter = hardwareMap.get(
                DcMotorEx.class, "shooterMain");

        shooter.setDirection(DcMotorEx.Direction.REVERSE);


        // ==========================================
        // HARDWARE OPTION 2: SHOOTER TOP
        // Uncomment this block and comment out
        // OPTION 1 when testing shooterTop.
        // ==========================================

        /*
        shooter = hardwareMap.get(
                DcMotorEx.class, "shooterTop");

        shooter.setDirection(DcMotorEx.Direction.FORWARD);
        */


        // ==========================================
        // INITIALIZATION
        // ==========================================

        shooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooter.setPower(0);

        battery = hardwareMap.voltageSensor.iterator().next();

        // Button edge detection
        boolean prevUp = false;
        boolean prevDown = false;
        boolean prevLeft = false;
        boolean prevRight = false;
        boolean prevA = false;
        boolean prevB = false;
        boolean prevLB = false;
        boolean prevRB = false;
        boolean prevLT = false;
        boolean prevRT = false;

        telemetry.addLine("FLYWHEEL TUNER");
        telemetry.addLine("A: Enable/Disable");
        telemetry.addLine("B: Stop and reset target");
        telemetry.addLine("D-pad: Adjust target velocity");
        telemetry.addLine("LB/RB: Adjust kV");
        telemetry.addLine("LT/RT: Adjust kP");
        telemetry.addLine("Starting gains: kV = 0, kP = 0");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {

            // ==========================================
            // BUTTON INPUTS
            // ==========================================

            boolean up = gamepad1.dpad_up;
            boolean down = gamepad1.dpad_down;
            boolean left = gamepad1.dpad_left;
            boolean right = gamepad1.dpad_right;

            boolean a = gamepad1.a;
            boolean b = gamepad1.b;

            boolean lb = gamepad1.left_bumper;
            boolean rb = gamepad1.right_bumper;

            boolean lt = gamepad1.left_trigger > 0.5;
            boolean rt = gamepad1.right_trigger > 0.5;


            // Target velocity adjustments

            if (up && !prevUp) {
                targetVelocity += 50;
            }

            if (down && !prevDown) {
                targetVelocity -= 50;
            }

            if (right && !prevRight) {
                targetVelocity += 250;
            }

            if (left && !prevLeft) {
                targetVelocity -= 250;
            }

            targetVelocity = Math.max(0, targetVelocity);


            // Toggle flywheel

            if (a && !prevA) {
                enabled = !enabled;
            }

            // Emergency stop / reset

            if (b && !prevB) {
                enabled = false;
                targetVelocity = 0;
                shooter.setPower(0);
            }


            // Feedforward adjustment
            // Each press changes kV by 0.0001

            if (rb && !prevRB) {
                kV += 0.0001;
            }

            if (lb && !prevLB) {
                kV = Math.max(0, kV - 0.0001);
            }


            // Proportional adjustment
            // Each press changes kP by 0.00005

            if (rt && !prevRT) {
                kP += 0.00005;
            }

            if (lt && !prevLT) {
                kP = Math.max(0, kP - 0.00005);
            }


            // Update button states

            prevUp = up;
            prevDown = down;
            prevLeft = left;
            prevRight = right;

            prevA = a;
            prevB = b;

            prevLB = lb;
            prevRB = rb;
            prevLT = lt;
            prevRT = rt;


            // ==========================================
            // FLYWHEEL CONTROLLER
            // ==========================================

            double actualVelocity = shooter.getVelocity();

            double error = targetVelocity - actualVelocity;

            double voltage = battery.getVoltage();

            if (voltage < 1) {
                voltage = 12.0;
            }

            double feedforwardVoltage = kV * targetVelocity;

            double feedbackVoltage = kP * error;

            double outputVoltage =
                    feedforwardVoltage + feedbackVoltage;

            double motorPower = outputVoltage / voltage;

            motorPower = Math.max(-1.0,
                    Math.min(1.0, motorPower));

            if (enabled && targetVelocity > 0) {
                shooter.setPower(motorPower);
            } else {
                shooter.setPower(0);
            }


            // ==========================================
            // TELEMETRY
            // ==========================================

            telemetry.addLine("========== FLYWHEEL TUNER ==========");

            telemetry.addData("Status",
                    enabled ? "RUNNING" : "STOPPED");

            telemetry.addLine("");

            telemetry.addData("Target Velocity",
                    "%.1f ticks/sec", targetVelocity);

            telemetry.addData("Actual Velocity",
                    "%.1f ticks/sec", actualVelocity);

            telemetry.addData("Velocity Error",
                    "%.1f ticks/sec", error);

            telemetry.addLine("");

            telemetry.addData("kV", "%.6f", kV);
            telemetry.addData("kP", "%.6f", kP);

            telemetry.addLine("");

            telemetry.addData("Feedforward Voltage",
                    "%.3f V", feedforwardVoltage);

            telemetry.addData("Feedback Voltage",
                    "%.3f V", feedbackVoltage);

            telemetry.addData("Total Output Voltage",
                    "%.3f V", outputVoltage);

            telemetry.addData("Battery Voltage",
                    "%.2f V", voltage);

            telemetry.addData("Motor Power",
                    "%.3f", enabled ? motorPower : 0);

            telemetry.addLine("");
            telemetry.addLine("A: Toggle | B: Stop/reset");
            telemetry.addLine("D-pad: Target velocity");
            telemetry.addLine("LB/RB: kV -/+");
            telemetry.addLine("LT/RT: kP -/+");

            telemetry.update();

            idle();
        }

        shooter.setPower(0);
    }
}
