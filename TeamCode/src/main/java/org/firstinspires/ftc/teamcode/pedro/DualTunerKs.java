
package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
@Disabled
@TeleOp(name = "Dual KS Flywheel Tuner", group = "Tuning")
public class DualTunerKs extends LinearOpMode {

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
    private double mainKS = 0.0;

    private double mainTargetVelocity = 900;

    // ==========================================
    // BACK FLYWHEEL SETTINGS
    // ==========================================

    private double backKV = 0.00575;
    private double backKP = 0.0002;
    private double backKS = 0.0;

    private double backTargetVelocity = 1100;

    // ==========================================
    // TUNING ADJUSTMENTS
    // ==========================================

    private double kVStep = 0.0001;
    private boolean fineKV = false;

    private final double kPStep = 0.00005;
    private final double kSStep = 0.05;

    private boolean tuningMain = true;
    private boolean enabled = false;

    @Override
    public void runOpMode() {

        // ==========================================
        // MAIN FLYWHEEL
        // ==========================================

        shooterMain = hardwareMap.get(
                DcMotorEx.class, "shooterMain");

        shooterMain.setDirection(DcMotorEx.Direction.REVERSE);
        shooterMain.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooterMain.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooterMain.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooterMain.setPower(0);

        // ==========================================
        // BACK FLYWHEEL
        // ==========================================

        shooterTop = hardwareMap.get(
                DcMotorEx.class, "shooterTop");

        shooterTop.setDirection(DcMotorEx.Direction.FORWARD);
        shooterTop.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooterTop.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooterTop.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooterTop.setPower(0);

        // ==========================================
        // INTAKES
        // ==========================================

        intake1 = hardwareMap.get(
                DcMotorEx.class, "intake1");

        intake2 = hardwareMap.get(
                DcMotor.class, "intake2");

        intake1.setDirection(DcMotorEx.Direction.REVERSE);
        intake2.setDirection(DcMotor.Direction.REVERSE);

        intake1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intake2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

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

        boolean prevG2Up = false;
        boolean prevG2Down = false;

        // ==========================================
        // INITIAL TELEMETRY
        // ==========================================

        telemetry.addLine("DUAL FLYWHEEL TUNER");
        telemetry.addLine("");
        telemetry.addLine("GAMEPAD 1:");
        telemetry.addLine("A: Enable/Disable both");
        telemetry.addLine("B: Emergency stop");
        telemetry.addLine("X: Select Main/Back");
        telemetry.addLine("Y: Toggle fine kV");
        telemetry.addLine("D-pad: Adjust target");
        telemetry.addLine("LB/RB: kV -/+");
        telemetry.addLine("LT/RT: kP -/+");
        telemetry.addLine("");
        telemetry.addLine("GAMEPAD 2:");
        telemetry.addLine("D-pad Up/Down: kS +/-");
        telemetry.addLine("RB: Run intakes");
        telemetry.addLine("LB: Stop intakes");
        telemetry.addLine("RT: Reverse intakes");
        telemetry.update();

        waitForStart();

        // ==========================================
        // MAIN LOOP
        // ==========================================

        while (opModeIsActive()) {

            // ==========================================
            // GAMEPAD 1 INPUTS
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

            // ==========================================
            // GAMEPAD 2 kS INPUTS
            // ==========================================

            boolean g2Up = gamepad2.dpad_up;
            boolean g2Down = gamepad2.dpad_down;

            if (g2Up && !prevG2Up) {
                if (tuningMain) {
                    mainKS += kSStep;
                } else {
                    backKS += kSStep;
                }
            }

            if (g2Down && !prevG2Down) {
                if (tuningMain) {
                    mainKS = Math.max(0, mainKS - kSStep);
                } else {
                    backKS = Math.max(0, backKS - kSStep);
                }
            }

            prevG2Up = g2Up;
            prevG2Down = g2Down;

            // ==========================================
            // SELECT FLYWHEEL
            // ==========================================

            if (x && !prevX) {
                tuningMain = !tuningMain;
            }

            // ==========================================
            // TARGET VELOCITY
            // ==========================================

            if (up && !prevUp) {
                if (tuningMain) {
                    mainTargetVelocity += 50;
                } else {
                    backTargetVelocity += 50;
                }
            }

            if (down && !prevDown) {
                if (tuningMain) {
                    mainTargetVelocity -= 50;
                } else {
                    backTargetVelocity -= 50;
                }
            }

            if (right && !prevRight) {
                if (tuningMain) {
                    mainTargetVelocity += 250;
                } else {
                    backTargetVelocity += 250;
                }
            }

            if (left && !prevLeft) {
                if (tuningMain) {
                    mainTargetVelocity -= 250;
                } else {
                    backTargetVelocity -= 250;
                }
            }

            mainTargetVelocity = Math.max(0, mainTargetVelocity);
            backTargetVelocity = Math.max(0, backTargetVelocity);

            // ==========================================
            // ENABLE / DISABLE
            // ==========================================

            if (a && !prevA) {
                enabled = !enabled;
            }

            if (b && !prevB) {
                enabled = false;
                shooterMain.setPower(0);
                shooterTop.setPower(0);
            }

            // ==========================================
            // kV PRECISION
            // ==========================================

            if (y && !prevY) {
                fineKV = !fineKV;
                kVStep = fineKV ? 0.000025 : 0.0001;
            }

            // ==========================================
            // kV ADJUSTMENT
            // ==========================================

            if (rb && !prevRB) {
                if (tuningMain) {
                    mainKV += kVStep;
                } else {
                    backKV += kVStep;
                }
            }

            if (lb && !prevLB) {
                if (tuningMain) {
                    mainKV = Math.max(0, mainKV - kVStep);
                } else {
                    backKV = Math.max(0, backKV - kVStep);
                }
            }

            // ==========================================
            // kP ADJUSTMENT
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
            // BATTERY
            // ==========================================

            double voltage = battery.getVoltage();

            if (voltage < 1) {
                voltage = 12.0;
            }

            // ==========================================
            // MAIN FLYWHEEL
            // ==========================================

            double mainActualVelocity = shooterMain.getVelocity();

            double mainError =
                    mainTargetVelocity - mainActualVelocity;

            double mainFeedforwardVoltage =
                    mainKV * mainTargetVelocity;

            double mainFeedbackVoltage =
                    mainKP * mainError;

            double mainStaticVoltage =
                    mainTargetVelocity > 0 ? mainKS : 0;

            double mainOutputVoltage =
                    mainFeedforwardVoltage
                            + mainFeedbackVoltage
                            + mainStaticVoltage;

            double mainMotorPower = KpFlywheelController.calculatePower(
                    mainTargetVelocity,
                    mainActualVelocity,
                    mainKV,
                    mainKP,
                    mainKS,
                    voltage
            );

            if (enabled && mainTargetVelocity > 0) {
                shooterMain.setPower(mainMotorPower);
            } else {
                shooterMain.setPower(0);
            }

            // ==========================================
            // BACK FLYWHEEL
            // ==========================================

            double backActualVelocity = shooterTop.getVelocity();

            double backError =
                    backTargetVelocity - backActualVelocity;

            double backFeedforwardVoltage =
                    backKV * backTargetVelocity;

            double backFeedbackVoltage =
                    backKP * backError;

            double backStaticVoltage =
                    backTargetVelocity > 0 ? backKS : 0;

            double backOutputVoltage =
                    backFeedforwardVoltage
                            + backFeedbackVoltage
                            + backStaticVoltage;

            double backMotorPower = KpFlywheelController.calculatePower(
                    backTargetVelocity,
                    backActualVelocity,
                    backKV,
                    backKP,
                    backKS,
                    voltage
            );

            if (enabled && backTargetVelocity > 0) {
                shooterTop.setPower(backMotorPower);
            } else {
                shooterTop.setPower(0);
            }

            // ==========================================
            // GAMEPAD 2: INTAKES
            // ==========================================

            if (gamepad2.right_bumper) {
                intake1.setPower(0.8);
                intake2.setPower(0);
            } else if (gamepad2.left_bumper) {
                intake1.setPower(0);
                intake2.setPower(0);
            } else if (gamepad2.right_trigger > 0.12) {
                intake1.setPower(-0.8);
                intake2.setPower(-0.8);
            } else if (gamepad2.a){
                intake2.setPower(0.8);
                intake1.setPower(0.8);
            }

            // ==========================================
            // TELEMETRY
            // ==========================================

            telemetry.addLine("========== DUAL FLYWHEEL TUNER ==========");

            telemetry.addData("Status", enabled ? "RUNNING" : "STOPPED");
            telemetry.addData("Currently Tuning", tuningMain ? "MAIN" : "BACK");
            telemetry.addData("kV Precision", fineKV ? "FINE" : "NORMAL");

            telemetry.addLine("");
            telemetry.addLine("========== MAIN FLYWHEEL ==========");

            telemetry.addData("Target", "%.1f ticks/sec", mainTargetVelocity);
            telemetry.addData("Actual", "%.1f ticks/sec", mainActualVelocity);
            telemetry.addData("Error", "%.1f ticks/sec", mainError);

            telemetry.addData("kV", "%.6f", mainKV);
            telemetry.addData("kP", "%.6f", mainKP);
            telemetry.addData("kS", "%.3f V", mainKS);

            telemetry.addData("Feedforward", "%.3f V", mainFeedforwardVoltage);
            telemetry.addData("Feedback", "%.3f V", mainFeedbackVoltage);
            telemetry.addData("Static Compensation", "%.3f V", mainStaticVoltage);
            telemetry.addData("Output Voltage", "%.3f V", mainOutputVoltage);
            telemetry.addData("Motor Power", "%.3f",
                    enabled ? mainMotorPower : 0);

            telemetry.addLine("");
            telemetry.addLine("========== BACK FLYWHEEL ==========");

            telemetry.addData("Target", "%.1f ticks/sec", backTargetVelocity);
            telemetry.addData("Actual", "%.1f ticks/sec", backActualVelocity);
            telemetry.addData("Error", "%.1f ticks/sec", backError);

            telemetry.addData("kV", "%.6f", backKV);
            telemetry.addData("kP", "%.6f", backKP);
            telemetry.addData("kS", "%.3f V", backKS);

            telemetry.addData("Feedforward", "%.3f V", backFeedforwardVoltage);
            telemetry.addData("Feedback", "%.3f V", backFeedbackVoltage);
            telemetry.addData("Static Compensation", "%.3f V", backStaticVoltage);
            telemetry.addData("Output Voltage", "%.3f V", backOutputVoltage);
            telemetry.addData("Motor Power", "%.3f",
                    enabled ? backMotorPower : 0);

            telemetry.addLine("");
            telemetry.addLine("========== BATTERY ==========");

            telemetry.addData("Battery Voltage", "%.2f V", voltage);

            telemetry.addLine("");
            telemetry.addLine("========== INTAKES ==========");

            telemetry.addData("Intake 1 Velocity", "%.1f", intake1.getVelocity());
            telemetry.addData("Intake 2 Power", "%.2f", intake2.getPower());

            telemetry.addLine("");
            telemetry.addLine("GAMEPAD 1:");
            telemetry.addLine("A: Enable/Disable | B: Emergency stop");
            telemetry.addLine("X: Select Main/Back | Y: Fine kV");
            telemetry.addLine("D-pad: Adjust target");
            telemetry.addLine("LB/RB: kV -/+ | LT/RT: kP -/+");

            telemetry.addLine("");
            telemetry.addLine("GAMEPAD 2:");
            telemetry.addLine("D-pad Up/Down: kS +/-");
            telemetry.addLine("RB: Intake forward | LB: Stop");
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
    }
}
