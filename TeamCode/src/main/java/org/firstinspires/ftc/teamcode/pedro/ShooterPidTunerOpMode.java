package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;

@TeleOp(name = "Dual Shooter PIDF Tuner", group = "Tuning")
public class ShooterPidTunerOpMode extends LinearOpMode {

    private enum GainParam {
        MAIN_P(0.50),
        MAIN_I(0.05),
        MAIN_D(0.25),
        MAIN_F(0.25),
        TOP_P(0.50),
        TOP_I(0.05),
        TOP_D(0.25),
        TOP_F(0.25),
        MAIN_RPM(100.0),
        TOP_RATIO(0.05);

        final double step;

        GainParam(double step) {
            this.step = step;
        }
    }

    @Override
    public void runOpMode() {
        DcMotorEx mainRoller = hardwareMap.get(DcMotorEx.class, RobotConstants.SHOOTER_MAIN_MOTOR_NAME);
        DcMotorEx topRoller = hardwareMap.get(DcMotorEx.class, RobotConstants.SHOOTER_TOP_MOTOR_NAME);
        IntakeController intake = new IntakeController(hardwareMap);

        mainRoller.setDirection(RobotConstants.SHOOTER_MAIN_DIRECTION);
        mainRoller.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        mainRoller.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        mainRoller.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        topRoller.setDirection(RobotConstants.SHOOTER_TOP_DIRECTION);
        topRoller.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        topRoller.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        topRoller.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        PIDFCoefficients mainBaseline = RobotConstants.AUTO_MAIN_FLYWHEEL_PIDF;
        PIDFCoefficients topBaseline = RobotConstants.AUTO_TOP_FLYWHEEL_PIDF;
        double mainP = mainBaseline.p, mainI = mainBaseline.i, mainD = mainBaseline.d, mainF = mainBaseline.f;
        double topP = topBaseline.p, topI = topBaseline.i, topD = topBaseline.d, topF = topBaseline.f;

        applyPidCoefficients(mainRoller, mainP, mainI, mainD, mainF);
        applyPidCoefficients(topRoller, topP, topI, topD, topF);

        // Match AutoRed's opening flywheel targets of 1050 and 1280 ticks/s.
        double targetMainRpm = 1050.0 * 60.0 / RobotConstants.SHOOTER_TICKS_PER_REV;
        double topRatio = 1280.0 / 1050.0;

        GainParam selected = GainParam.MAIN_P;
        boolean motorsEnabled = false;
        boolean measuringVolley = false;
        boolean hasVolley = false;
        double minMainRpm = 0.0;
        double minTopRpm = 0.0;
        double volleyMainTarget = 0.0;
        double volleyTopTarget = 0.0;

        ElapsedTime navTimer = new ElapsedTime();
        ElapsedTime adjustTimer = new ElapsedTime();

        telemetry.addLine("A = Shooter ON | B = Shooter OFF");
        telemetry.addLine("LT = Intake Ball | RT = Feed to Shoot | X = Eject");
        telemetry.addLine("D-Pad or Left Stick = Select & Adjust Gains");
        telemetry.update();
        waitForStart();

        try {
            while (opModeIsActive()) {
                // Shooter ON / OFF
                if (gamepad1.a) {
                    motorsEnabled = true;
                }
                if (gamepad1.b) {
                    motorsEnabled = false;
                }

                // Intake & Shoot Trigger Controls for Live Ball Testing
                boolean feeding = !gamepad1.x && gamepad1.right_trigger > 0.2;
                if (gamepad1.x) {
                    intake.eject();
                } else if (feeding) {
                    intake.feedToShoot();
                } else if (gamepad1.left_trigger > 0.2) {
                    intake.intakeIn();
                } else {
                    intake.stop();
                }

                // Move cursor Left / Right (D-Pad or Left Stick X)
                boolean moveRight = gamepad1.dpad_right || gamepad1.left_stick_x > 0.5;
                boolean moveLeft = gamepad1.dpad_left || gamepad1.left_stick_x < -0.5;

                if ((moveRight || moveLeft) && navTimer.milliseconds() >= 220) {
                    int dir = moveRight ? 1 : -1;
                    int idx = (selected.ordinal() + dir + GainParam.values().length) % GainParam.values().length;
                    selected = GainParam.values()[idx];
                    navTimer.reset();
                }

                // Adjust selected parameter Up / Down (D-Pad or Left Stick Y)
                boolean moveUp = gamepad1.dpad_up || gamepad1.left_stick_y < -0.5;
                boolean moveDown = gamepad1.dpad_down || gamepad1.left_stick_y > 0.5;

                double delta = 0.0;
                if ((moveUp || moveDown) && adjustTimer.milliseconds() >= 150) {
                    delta = (moveUp ? 1.0 : -1.0) * selected.step;
                    adjustTimer.reset();
                }

                if (delta != 0.0) {
                    switch (selected) {
                        case MAIN_F: mainF = Math.max(0.0, mainF + delta); break;
                        case MAIN_P: mainP = Math.max(0.0, mainP + delta); break;
                        case MAIN_I: mainI = Math.max(0.0, mainI + delta); break;
                        case MAIN_D: mainD = Math.max(0.0, mainD + delta); break;
                        case TOP_F: topF = Math.max(0.0, topF + delta); break;
                        case TOP_P: topP = Math.max(0.0, topP + delta); break;
                        case TOP_I: topI = Math.max(0.0, topI + delta); break;
                        case TOP_D: topD = Math.max(0.0, topD + delta); break;
                        case MAIN_RPM:
                            targetMainRpm = Math.max(0.0, Math.min(RobotConstants.MAX_SHOOTER_RPM, targetMainRpm + delta));
                            break;
                        case TOP_RATIO:
                            topRatio = Math.max(0.0, Math.min(2.0, topRatio + delta));
                            break;
                    }
                    applyPidCoefficients(mainRoller, mainP, mainI, mainD, mainF);
                    applyPidCoefficients(topRoller, topP, topI, topD, topF);
                }

                double cmdMainRpm = motorsEnabled ? targetMainRpm : 0.0;
                double cmdTopRpm = motorsEnabled
                        ? Math.min(RobotConstants.MAX_SHOOTER_RPM, targetMainRpm * topRatio)
                        : 0.0;

                mainRoller.setVelocity((cmdMainRpm * RobotConstants.SHOOTER_TICKS_PER_REV) / 60.0);
                topRoller.setVelocity((cmdTopRpm * RobotConstants.SHOOTER_TICKS_PER_REV) / 60.0);

                double curMainRpm = (mainRoller.getVelocity() * 60.0) / RobotConstants.SHOOTER_TICKS_PER_REV;
                double curTopRpm = (topRoller.getVelocity() * 60.0) / RobotConstants.SHOOTER_TICKS_PER_REV;

                boolean measureNow = motorsEnabled && feeding && cmdMainRpm > 0 && cmdTopRpm > 0;
                if (measureNow) {
                    if (!measuringVolley) {
                        minMainRpm = curMainRpm;
                        minTopRpm = curTopRpm;
                        volleyMainTarget = cmdMainRpm;
                        volleyTopTarget = cmdTopRpm;
                        hasVolley = true;
                    } else {
                        minMainRpm = Math.min(minMainRpm, curMainRpm);
                        minTopRpm = Math.min(minTopRpm, curTopRpm);
                    }
                }
                measuringVolley = measureNow;

                PIDFCoefficients m = mainRoller.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);
                PIDFCoefficients t = topRoller.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);

                telemetry.addData("Shooter", motorsEnabled ? "RUNNING (B=OFF)" : "STOPPED (A=ON)");
                telemetry.addData("EDITING", "%s (step %.2f)", selected.name(), selected.step);
                telemetry.addData("Main RPM", "%.0f / %.0f (Pwr %.2f)%s",
                        curMainRpm, cmdMainRpm, mainRoller.getPower(), selected == GainParam.MAIN_RPM ? "  <--" : "");
                telemetry.addData("Top RPM", "%.0f / %.0f (Pwr %.2f, Ratio %.2f)%s",
                        curTopRpm, cmdTopRpm, topRoller.getPower(), topRatio, selected == GainParam.TOP_RATIO ? "  <--" : "");
                boolean atSpeed = motorsEnabled && cmdMainRpm > 0 && cmdTopRpm > 0
                        && Math.abs(curMainRpm - cmdMainRpm) <= RobotConstants.SHOOTER_RPM_TOLERANCE
                        && Math.abs(curTopRpm - cmdTopRpm) <= RobotConstants.SHOOTER_RPM_TOLERANCE;
                telemetry.addData("Both flywheels at speed", atSpeed);
                if (hasVolley) {
                    telemetry.addData("Volley minimum RPM", "main %.0f / %.0f, top %.0f / %.0f",
                            minMainRpm, volleyMainTarget, minTopRpm, volleyTopTarget);
                }
                telemetry.addData("Main F / P / I / D", "%.2f%s | %.2f%s | %.2f%s | %.2f%s",
                        m.f, selected == GainParam.MAIN_F ? "<" : "",
                        m.p, selected == GainParam.MAIN_P ? "<" : "",
                        m.i, selected == GainParam.MAIN_I ? "<" : "",
                        m.d, selected == GainParam.MAIN_D ? "<" : "");
                telemetry.addData("Top  F / P / I / D", "%.2f%s | %.2f%s | %.2f%s | %.2f%s",
                        t.f, selected == GainParam.TOP_F ? "<" : "",
                        t.p, selected == GainParam.TOP_P ? "<" : "",
                        t.i, selected == GainParam.TOP_I ? "<" : "",
                        t.d, selected == GainParam.TOP_D ? "<" : "");
                telemetry.update();
                idle();
            }
        } finally {
            intake.stop();
            mainRoller.setVelocity(0.0);
            topRoller.setVelocity(0.0);
        }
    }

    private static void applyPidCoefficients(DcMotorEx motor, double p, double i, double d, double f) {
        motor.setVelocityPIDFCoefficients(p, i, d, f);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }
}
