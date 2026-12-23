
package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
@Disabled
@TeleOp(name = "Dual Flywheel Integral Tuner", group = "Tuning")
public class TwoFlywheelIntegralTuner extends LinearOpMode {

    // ==========================================
    // HARDWARE
    // ==========================================

    private DcMotorEx shooterMain;
    private DcMotorEx shooterTop;

    private DcMotorEx intake1;
    private DcMotor intake2;

    private VoltageSensor battery;

    // ==========================================
    // MAIN FLYWHEEL SETTINGS
    // ==========================================

    private double mainKV = 0.005375;
    private double mainKP = 0.000600;
    private double mainKI = 0.0;

    private double mainTargetVelocity = 1000;

    // Integral of velocity error, accumulated over time.
    private double mainIntegralError = 0.0;

    // ==========================================
    // BACK FLYWHEEL SETTINGS
    // ==========================================

    private double backKV = 0.00575;
    private double backKP = 0.0002;
    private double backKI = 0.0;

    private double backTargetVelocity = 1200;

    private double backIntegralError = 0.0;

    // ==========================================
    // TUNING ADJUSTMENTS
    // ==========================================

    private final double kPStep = 0.00005;

    private final double normalKIStep = 0.0001;
    private final double fineKIStep = 0.000025;

    private double kIStep = normalKIStep;
    private boolean fineKI = false;

    // Maximum voltage contribution from integral.
    private static final double MAX_INTEGRAL_VOLTAGE = 1.0;

    // Maximum dt accepted by the controller.
    private static final double MAX_DT = 0.1;

    // true = main, false = back
    private boolean tuningMain = true;

    private boolean enabled = false;

    // ==========================================
    // HELPER
    // ==========================================

    private double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }

    @Override
    public void runOpMode() {

        // ==========================================
        // MAIN FLYWHEEL
        // ==========================================

        shooterMain = hardwareMap.get(
                DcMotorEx.class, "shooterMain");

        shooterMain.setDirection(
                DcMotorEx.Direction.REVERSE);

        shooterMain.setMode(
                DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        shooterMain.setMode(
                DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        shooterMain.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.FLOAT);

        shooterMain.setPower(0);

        // ==========================================
        // BACK FLYWHEEL
        // ==========================================

        shooterTop = hardwareMap.get(
                DcMotorEx.class, "shooterTop");

        shooterTop.setDirection(
                DcMotorEx.Direction.FORWARD);

        shooterTop.setMode(
                DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        shooterTop.setMode(
                DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        shooterTop.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.FLOAT);

        shooterTop.setPower(0);

        // ==========================================
        // INTAKE HARDWARE
        // ==========================================

        intake1 = hardwareMap.get(
                DcMotorEx.class, "intake1");

        intake2 = hardwareMap.get(
                DcMotor.class, "intake2");

        intake1.setDirection(
                DcMotorEx.Direction.REVERSE);

        intake2.setDirection(
                DcMotor.Direction.REVERSE);

        intake1.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE);

        intake2.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE);

        intake1.setPower(0);
        intake2.setPower(0);

        // ==========================================
        // BATTERY
        // ==========================================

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
        boolean prevX = false;
        boolean prevY = false;

        boolean prevLB = false;
        boolean prevRB = false;

        boolean prevLT = false;
        boolean prevRT = false;

        // ==========================================
        // INITIAL TELEMETRY
        // ==========================================

        telemetry.addLine("DUAL FLYWHEEL INTEGRAL TUNER");
        telemetry.addLine("");

        telemetry.addLine("GAMEPAD 1:");
        telemetry.addLine("A: Enable/Disable both");
        telemetry.addLine("B: Emergency stop");
        telemetry.addLine("X: Select Main/Back");
        telemetry.addLine("Y: Toggle fine kI adjustment");
        telemetry.addLine("D-pad: Adjust selected target");
        telemetry.addLine("LB/RB: Selected kI -/+");
        telemetry.addLine("LT/RT: Selected kP -/+");

        telemetry.addLine("");
        telemetry.addLine("GAMEPAD 2:");
        telemetry.addLine("RB: Run intakes");
        telemetry.addLine("LB: Stop intakes");
        telemetry.addLine("RT: Reverse intakes");

        telemetry.update();

        waitForStart();

        // ==========================================
        // LOOP TIMING
        // ==========================================

        long lastLoopTime = System.nanoTime();

        // ==========================================
        // MAIN LOOP
        // ==========================================

        while (opModeIsActive()) {

            // ==========================================
            // CALCULATE LOOP DT
            // ==========================================

            long currentTime = System.nanoTime();

            double rawDt =
                    (currentTime - lastLoopTime) / 1_000_000_000.0;

            lastLoopTime = currentTime;

            double dt = clamp(rawDt, 0.0, MAX_DT);

            // ==========================================
            // GAMEPAD INPUTS
            // ==========================================

            boolean up = gamepad1.dpad_up;
            boolean down = gamepad1.dpad_down;
            boolean left = gamepad1.dpad_left;
            boolean right = gamepad1.dpad_right;

            boolean a = gamepad1.a;
            boolean b = gamepad1.b;
            boolean x = gamepad1.x;
            boolean y = gamepad1.y;

            boolean lb = gamepad1.left_bumper;
            boolean rb = gamepad1.right_bumper;

            boolean lt = gamepad1.left_trigger > 0.5;
            boolean rt = gamepad1.right_trigger > 0.5;

            boolean mainTargetChanged = false;
            boolean backTargetChanged = false;

            // ==========================================
            // SELECT FLYWHEEL
            // ==========================================

            if (x && !prevX) {
                tuningMain = !tuningMain;
            }

            // ==========================================
            // TARGET VELOCITY ADJUSTMENT
            // ==========================================

            if (up && !prevUp) {

                if (tuningMain) {
                    mainTargetVelocity += 50;
                    mainTargetChanged = true;
                } else {
                    backTargetVelocity += 50;
                    backTargetChanged = true;
                }
            }

            if (down && !prevDown) {

                if (tuningMain) {
                    mainTargetVelocity -= 50;
                    mainTargetChanged = true;
                } else {
                    backTargetVelocity -= 50;
                    backTargetChanged = true;
                }
            }

            if (right && !prevRight) {

                if (tuningMain) {
                    mainTargetVelocity += 250;
                    mainTargetChanged = true;
                } else {
                    backTargetVelocity += 250;
                    backTargetChanged = true;
                }
            }

            if (left && !prevLeft) {

                if (tuningMain) {
                    mainTargetVelocity -= 250;
                    mainTargetChanged = true;
                } else {
                    backTargetVelocity -= 250;
                    backTargetChanged = true;
                }
            }

            mainTargetVelocity =
                    Math.max(0, mainTargetVelocity);

            backTargetVelocity =
                    Math.max(0, backTargetVelocity);

            // Clear old accumulated error when changing targets.
            if (mainTargetChanged) {
                mainIntegralError = 0.0;
            }

            if (backTargetChanged) {
                backIntegralError = 0.0;
            }

            // ==========================================
            // ENABLE / DISABLE BOTH FLYWHEELS
            // ==========================================

            if (a && !prevA) {
                enabled = !enabled;
            }

            // ==========================================
            // EMERGENCY STOP
            // ==========================================

            if (b && !prevB) {

                enabled = false;

                mainIntegralError = 0.0;
                backIntegralError = 0.0;

                shooterMain.setPower(0);
                shooterTop.setPower(0);
            }

            // ==========================================
            // kI PRECISION TOGGLE
            // ==========================================

            if (y && !prevY) {

                fineKI = !fineKI;

                kIStep = fineKI
                        ? fineKIStep
                        : normalKIStep;
            }

            // ==========================================
            // INTEGRAL ADJUSTMENT
            // ==========================================

            if (rb && !prevRB) {

                if (tuningMain) {
                    mainKI += kIStep;
                } else {
                    backKI += kIStep;
                }
            }

            if (lb && !prevLB) {

                if (tuningMain) {
                    mainKI = Math.max(0, mainKI - kIStep);
                } else {
                    backKI = Math.max(0, backKI - kIStep);
                }
            }

            // ==========================================
            // PROPORTIONAL ADJUSTMENT
            // ==========================================

            if (rt && !prevRT) {

                if (tuningMain) {
                    mainKP += kPStep;
                } else {
                    backKP += kPStep;
                }
            }

            if (lt && !prevLT) {

                if (tuningMain) {
                    mainKP = Math.max(0, mainKP - kPStep);
                } else {
                    backKP = Math.max(0, backKP - kPStep);
                }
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
            prevX = x;
            prevY = y;

            prevLB = lb;
            prevRB = rb;

            prevLT = lt;
            prevRT = rt;

            // ==========================================
            // BATTERY VOLTAGE
            // ==========================================

            double voltage = battery.getVoltage();

            if (voltage < 1) {
                voltage = 12.0;
            }

            // ==========================================
            // MAIN FLYWHEEL CONTROLLER
            // ==========================================

            double mainActualVelocity =
                    shooterMain.getVelocity();

            double mainError =
                    mainTargetVelocity - mainActualVelocity;

            double mainFeedforwardVoltage =
                    mainKV * mainTargetVelocity;

            double mainFeedbackVoltage =
                    mainKP * mainError;

            // Reset integral when disabled.
            if (!enabled || mainTargetVelocity <= 0 || mainKI <= 0) {
                mainIntegralError = 0.0;
            } else if (dt > 0) {

                // Candidate accumulated error.
                double candidateIntegral =
                        mainIntegralError + mainError * dt;

                // Limit integral contribution to prevent windup.
                double maxIntegralError =
                        MAX_INTEGRAL_VOLTAGE / mainKI;

                candidateIntegral = clamp(
                        candidateIntegral,
                        -maxIntegralError,
                        maxIntegralError
                );

                double candidateIntegralVoltage =
                        mainKI * candidateIntegral;

                double candidateOutputVoltage =
                        mainFeedforwardVoltage
                                + mainFeedbackVoltage
                                + candidateIntegralVoltage;

                // Conditional integration:
                // Do not accumulate error if doing so would
                // push the motor further into output saturation.
                boolean pushingUpperLimit =
                        candidateOutputVoltage > voltage
                                && mainError > 0;

                boolean pushingLowerLimit =
                        candidateOutputVoltage < 0
                                && mainError < 0;

                if (!pushingUpperLimit && !pushingLowerLimit) {
                    mainIntegralError = candidateIntegral;
                }
            }

            double mainIntegralVoltage =
                    clamp(
                            mainKI * mainIntegralError,
                            -MAX_INTEGRAL_VOLTAGE,
                            MAX_INTEGRAL_VOLTAGE
                    );

            double mainOutputVoltage =
                    mainFeedforwardVoltage
                            + mainFeedbackVoltage
                            + mainIntegralVoltage;

            double mainMotorPower =
                    mainOutputVoltage / voltage;

            mainMotorPower = clamp(mainMotorPower, 0.0, 1.0);

            if (enabled && mainTargetVelocity > 0) {
                shooterMain.setPower(mainMotorPower);
            } else {
                shooterMain.setPower(0);
            }

            // ==========================================
            // BACK FLYWHEEL CONTROLLER
            // ==========================================

            double backActualVelocity =
                    shooterTop.getVelocity();

            double backError =
                    backTargetVelocity - backActualVelocity;

            double backFeedforwardVoltage =
                    backKV * backTargetVelocity;

            double backFeedbackVoltage =
                    backKP * backError;

            if (!enabled || backTargetVelocity <= 0 || backKI <= 0) {
                backIntegralError = 0.0;
            } else if (dt > 0) {

                double candidateIntegral =
                        backIntegralError + backError * dt;

                double maxIntegralError =
                        MAX_INTEGRAL_VOLTAGE / backKI;

                candidateIntegral = clamp(
                        candidateIntegral,
                        -maxIntegralError,
                        maxIntegralError
                );

                double candidateIntegralVoltage =
                        backKI * candidateIntegral;

                double candidateOutputVoltage =
                        backFeedforwardVoltage
                                + backFeedbackVoltage
                                + candidateIntegralVoltage;

                boolean pushingUpperLimit =
                        candidateOutputVoltage > voltage
                                && backError > 0;

                boolean pushingLowerLimit =
                        candidateOutputVoltage < 0
                                && backError < 0;

                if (!pushingUpperLimit && !pushingLowerLimit) {
                    backIntegralError = candidateIntegral;
                }
            }

            double backIntegralVoltage =
                    clamp(
                            backKI * backIntegralError,
                            -MAX_INTEGRAL_VOLTAGE,
                            MAX_INTEGRAL_VOLTAGE
                    );

            double backOutputVoltage =
                    backFeedforwardVoltage
                            + backFeedbackVoltage
                            + backIntegralVoltage;

            double backMotorPower =
                    backOutputVoltage / voltage;

            backMotorPower = clamp(backMotorPower, 0.0, 1.0);

            if (enabled && backTargetVelocity > 0) {
                shooterTop.setPower(backMotorPower);
            } else {
                shooterTop.setPower(0);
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

            telemetry.addLine(
                    "========== DUAL FLYWHEEL PI TUNER ==========");

            telemetry.addData(
                    "Status",
                    enabled ? "RUNNING" : "STOPPED");

            telemetry.addData(
                    "Currently Tuning",
                    tuningMain ? "MAIN <<<" : "BACK <<<");

            telemetry.addData(
                    "kI Precision",
                    fineKI ? "FINE" : "NORMAL");

            telemetry.addData(
                    "kI Step",
                    "%.6f", kIStep);

            telemetry.addData(
                    "Loop dt",
                    "%.4f sec", dt);

            telemetry.addLine("");
            telemetry.addLine("========== MAIN FLYWHEEL ==========");

            telemetry.addData(
                    "Main Target",
                    "%.1f ticks/sec", mainTargetVelocity);

            telemetry.addData(
                    "Main Actual",
                    "%.1f ticks/sec", mainActualVelocity);

            telemetry.addData(
                    "Main Error",
                    "%.1f ticks/sec", mainError);

            telemetry.addData(
                    "Main kV",
                    "%.6f", mainKV);

            telemetry.addData(
                    "Main kP",
                    "%.6f", mainKP);

            telemetry.addData(
                    "Main kI",
                    "%.6f", mainKI);

            telemetry.addData(
                    "Main Feedforward",
                    "%.3f V", mainFeedforwardVoltage);

            telemetry.addData(
                    "Main P Feedback",
                    "%.3f V", mainFeedbackVoltage);

            telemetry.addData(
                    "Main I Feedback",
                    "%.3f V", mainIntegralVoltage);

            telemetry.addData(
                    "Main Integral Error",
                    "%.2f ticks", mainIntegralError);

            telemetry.addData(
                    "Main Output Voltage",
                    "%.3f V", mainOutputVoltage);

            telemetry.addData(
                    "Main Motor Power",
                    "%.3f", enabled ? mainMotorPower : 0);

            telemetry.addLine("");
            telemetry.addLine("========== BACK FLYWHEEL ==========");

            telemetry.addData(
                    "Back Target",
                    "%.1f ticks/sec", backTargetVelocity);

            telemetry.addData(
                    "Back Actual",
                    "%.1f ticks/sec", backActualVelocity);

            telemetry.addData(
                    "Back Error",
                    "%.1f ticks/sec", backError);

            telemetry.addData(
                    "Back kV",
                    "%.6f", backKV);

            telemetry.addData(
                    "Back kP",
                    "%.6f", backKP);

            telemetry.addData(
                    "Back kI",
                    "%.6f", backKI);

            telemetry.addData(
                    "Back Feedforward",
                    "%.3f V", backFeedforwardVoltage);

            telemetry.addData(
                    "Back P Feedback",
                    "%.3f V", backFeedbackVoltage);

            telemetry.addData(
                    "Back I Feedback",
                    "%.3f V", backIntegralVoltage);

            telemetry.addData(
                    "Back Integral Error",
                    "%.2f ticks", backIntegralError);

            telemetry.addData(
                    "Back Output Voltage",
                    "%.3f V", backOutputVoltage);

            telemetry.addData(
                    "Back Motor Power",
                    "%.3f", enabled ? backMotorPower : 0);

            telemetry.addLine("");
            telemetry.addLine("========== BATTERY ==========");

            telemetry.addData(
                    "Battery Voltage",
                    "%.2f V", voltage);

            telemetry.addLine("");
            telemetry.addLine("========== INTAKES ==========");

            telemetry.addData(
                    "Intake 1 Velocity",
                    "%.1f", intake1.getVelocity());

            telemetry.addData(
                    "Intake 2 Power",
                    "%.2f", intake2.getPower());

            telemetry.addLine("");
            telemetry.addLine("GAMEPAD 1:");
            telemetry.addLine("A: Toggle both | B: Emergency stop");
            telemetry.addLine("X: Select Main/Back");
            telemetry.addLine("Y: Toggle kI precision");
            telemetry.addLine("D-pad: Adjust selected target");
            telemetry.addLine("LB/RB: kI -/+");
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

        shooterMain.setPower(0);
        shooterTop.setPower(0);

        intake1.setPower(0);
        intake2.setPower(0);

        mainIntegralError = 0.0;
        backIntegralError = 0.0;
    }
}
