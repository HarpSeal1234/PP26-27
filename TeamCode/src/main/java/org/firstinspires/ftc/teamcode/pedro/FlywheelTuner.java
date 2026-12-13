
package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
@Disabled
@TeleOp(name = "Flywheel Tuner1", group = "Tuning")
public class FlywheelTuner extends LinearOpMode {

    private DcMotorEx shooter;

    private DcMotorEx intake1;
    private DcMotor intake2;

    // ==========================================
    // CONTROLLER GAINS
    // ==========================================

    private double kV = 0.005375;
    private double kP = 0.000600;
    /*private double kV = 0.00575;
    private double kP = 0.0002;*/

    private double kVStep = 0.0001;
    private boolean fineKV = false;

    // Target velocity in encoder ticks/second
    private double targetVelocity = 1200;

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

 /*       shooter = hardwareMap.get(
                DcMotorEx.class, "shooterTop");

        shooter.setDirection(DcMotorEx.Direction.FORWARD);*/


        // ==========================================
        // INTAKE HARDWARE
        // ==========================================

        intake1 = hardwareMap.get(
                DcMotorEx.class, "intake1");

        intake2 = hardwareMap.get(
                DcMotor.class, "intake2");

        intake1.setDirection(DcMotorEx.Direction.REVERSE);
        intake2.setDirection(DcMotor.Direction.REVERSE);

        intake1.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE);

        intake2.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE);

        intake1.setPower(0);
        intake2.setPower(0);


        // ==========================================
        // SHOOTER INITIALIZATION
        // ==========================================

        shooter.setMode(
                DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        shooter.setMode(
                DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        shooter.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.FLOAT);

        shooter.setPower(0);

        battery = hardwareMap.voltageSensor.iterator().next();


        // ==========================================
        // BUTTON EDGE DETECTION
        // ==========================================

        boolean prevUp = false;
        boolean prevDown = false;
        boolean prevLeft = false;
        boolean prevRight = false;

        boolean prevA = false;
        boolean prevB = false;
        boolean prevY = false;

        boolean prevLB = false;
        boolean prevRB = false;

        boolean prevLT = false;
        boolean prevRT = false;


        telemetry.addLine("FLYWHEEL TUNER");
        telemetry.addLine("GAMEPAD 1:");
        telemetry.addLine("A: Enable/Disable");
        telemetry.addLine("B: Emergency stop/reset");
        telemetry.addLine("Y: Toggle fine kV adjustment");
        telemetry.addLine("D-pad: Adjust target velocity");
        telemetry.addLine("LB/RB: Adjust kV");
        telemetry.addLine("LT/RT: Adjust kP");
        telemetry.addLine("");
        telemetry.addLine("GAMEPAD 2:");
        telemetry.addLine("RB: Run intakes");
        telemetry.addLine("LB: Stop intakes");
        telemetry.addLine("RT: Reverse intakes");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {

            // ==========================================
            // GAMEPAD 1: BUTTON INPUTS
            // ==========================================

            boolean up = gamepad1.dpad_up;
            boolean down = gamepad1.dpad_down;
            boolean left = gamepad1.dpad_left;
            boolean right = gamepad1.dpad_right;

            boolean a = gamepad1.a;
            boolean b = gamepad1.b;
            boolean y = gamepad1.y;

            boolean lb = gamepad1.left_bumper;
            boolean rb = gamepad1.right_bumper;

            boolean lt = gamepad1.left_trigger > 0.5;
            boolean rt = gamepad1.right_trigger > 0.5;


            // ==========================================
            // TARGET VELOCITY
            // ==========================================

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


            // ==========================================
            // ENABLE / DISABLE FLYWHEEL
            // ==========================================

            if (a && !prevA) {
                enabled = !enabled;
            }


            // ==========================================
            // EMERGENCY STOP / RESET
            // ==========================================

            if (b && !prevB) {
                enabled = false;
                targetVelocity = 0;
                shooter.setPower(0);
            }


            // ==========================================
            // kV PRECISION TOGGLE
            // ==========================================

            if (y && !prevY) {

                fineKV = !fineKV;

                kVStep = fineKV ? 0.000025 : 0.0001;
            }


            // ==========================================
            // FEEDFORWARD ADJUSTMENT
            // ==========================================

            if (rb && !prevRB) {
                kV += kVStep;
            }

            if (lb && !prevLB) {
                kV = Math.max(0, kV - kVStep);
            }


            // ==========================================
            // PROPORTIONAL ADJUSTMENT
            // ==========================================

            if (rt && !prevRT) {
                kP += 0.00005;
            }

            if (lt && !prevLT) {
                kP = Math.max(0, kP - 0.00005);
            }


            // ==========================================
            // UPDATE BUTTON STATES
            // ==========================================

            prevUp = up;
            prevDown = down;
            prevLeft = left;
            prevRight = right;

            prevA = a;
            prevB = b;
            prevY = y;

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

            double feedforwardVoltage =
                    kV * targetVelocity;

            double feedbackVoltage =
                    kP * error;

            double outputVoltage =
                    feedforwardVoltage + feedbackVoltage;

            double motorPower =
                    outputVoltage / voltage;

            motorPower = Math.max(-1.0,
                    Math.min(1.0, motorPower));

            if (enabled && targetVelocity > 0) {
                shooter.setPower(motorPower);
            } else {
                shooter.setPower(0);
            }


            // ==========================================
            // GAMEPAD 2: INTAKE CONTROLS
            // ==========================================

            if (gamepad2.right_bumper) {

                intake1.setPower(0.8);
                intake2.setPower(0.8);

            } else if (gamepad2.left_bumper) {

                intake1.setPower(0);
                intake2.setPower(0);

            } else if (gamepad2.right_trigger > 0.12) {

                intake1.setPower(-0.8);
                intake2.setPower(-0.8);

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
            telemetry.addData("kV Step", "%.6f", kVStep);

            telemetry.addData("kV Precision",
                    fineKV ? "FINE" : "NORMAL");

            telemetry.addData("kP", "%.6f", kP);

            telemetry.addLine("");

            telemetry.addData("Feedforward Voltage",
                    "%.3f V", feedforwardVoltage);

            telemetry.addData("Feedback Voltage",
                    "%.3f V", feedbackVoltage);

            telemetry.addData("Output Voltage",
                    "%.3f V", outputVoltage);

            telemetry.addData("Battery Voltage",
                    "%.2f V", voltage);

            telemetry.addData("Motor Power",
                    "%.3f", enabled ? motorPower : 0);

            telemetry.addLine("");

            telemetry.addData("Intake 1 Velocity",
                    "%.1f", intake1.getVelocity());

            telemetry.addData("Intake 2 Power",
                    "%.2f", intake2.getPower());

            telemetry.addLine("");
            telemetry.addLine("GAMEPAD 1:");
            telemetry.addLine("A: Toggle | B: Stop/reset");
            telemetry.addLine("Y: Toggle kV precision");
            telemetry.addLine("D-pad: Target velocity");
            telemetry.addLine("LB/RB: kV -/+");
            telemetry.addLine("LT/RT: kP -/+");

            telemetry.addLine("");
            telemetry.addLine("GAMEPAD 2:");
            telemetry.addLine("RB: Intake forward");
            telemetry.addLine("LB: Intake stop");
            telemetry.addLine("RT: Intake reverse");

            telemetry.update();

            idle();
        }

        // ==========================================
        // SHUTDOWN
        // ==========================================

        shooter.setPower(0);
        intake1.setPower(0);
        intake2.setPower(0);
    }
}
