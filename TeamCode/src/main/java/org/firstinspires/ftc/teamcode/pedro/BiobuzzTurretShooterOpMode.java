package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

@TeleOp(name = "BIOBUZZ Turret Aim & Distance Shooter", group = "BIOBUZZ")
public class BiobuzzTurretShooterOpMode extends LinearOpMode {

    public Servo hood = null;
    private double hoodPos = OrcaConstants.HOOD_DOWN; // Initialized to 0.6

    private double targetRpm = 1000.0;

    // Single-click debounce flags
    private boolean lastDpadUp = false;
    private boolean lastDpadDown = false;
    private boolean lastX = false;
    private boolean lastY = false;
    public DcMotorEx shooterMain = null;
    public DcMotorEx shooterTop = null;


    @Override
    public void runOpMode() {
        TurretAimController turret = new TurretAimController(
                hardwareMap, TurretAimController.AllianceTarget.RED_HIVES);
//        ShooterController shooter = new ShooterController(hardwareMap);
        IntakeController intake = new IntakeController(hardwareMap);

        // ==========================================
        // MAIN FLYWHEEL (ENCODER PIDF)
        // ==========================================

        shooterMain = hardwareMap.get(DcMotorEx.class, "shooterMain");
        shooterMain.setDirection(DcMotorEx.Direction.REVERSE);
        shooterMain.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
//        shooterMain.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(KP1, KI1, KD1, KF1));
        shooterMain.setVelocity(0);

        // ==========================================
        // BACK FLYWHEEL (ENCODER PIDF)
        // ==========================================

        shooterTop = hardwareMap.get(DcMotorEx.class, "shooterTop");
        shooterTop.setDirection(DcMotorSimple.Direction.FORWARD);
        shooterTop.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
//        shooterTop.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(KP2, KI2, KD2, KF2));
        shooterTop.setVelocity(0);

        hood = hardwareMap.get(Servo.class, "hood");
        hood.setPosition(hoodPos);

        turret.start();

        try {
            telemetry.addLine("Turret & Dual-Roller PIDF Shooter initialized.");
            telemetry.addLine("Right Trigger: Shoot (Spin Flywheels + Intake 1 & 2)");
            telemetry.addLine("Left Trigger: Intake 1 Only");
            telemetry.addLine("[A] Stop (0 RPM) | [B] Preset 1000 RPM | [Y] +10 RPM | [X] -10 RPM");
            telemetry.addLine("D-Pad Up/Down to adjust Hood position (0.52 to 0.60).");
            telemetry.update();
            waitForStart();

            while (opModeIsActive()) {
                // Hood single-click adjustment by 0.01 per press
                boolean currentDpadUp = gamepad1.dpad_up || gamepad2.dpad_up;
                boolean currentDpadDown = gamepad1.dpad_down || gamepad2.dpad_down;

                if (currentDpadUp && !lastDpadUp) {
                    hoodPos -= 0.01; // Towards HOOD_UP (0.52)
                } else if (currentDpadDown && !lastDpadDown) {
                    hoodPos += 0.01; // Towards HOOD_DOWN (0.60)
                }

                lastDpadUp = currentDpadUp;
                lastDpadDown = currentDpadDown;

                hoodPos = Range.clip(hoodPos, OrcaConstants.HOOD_UP, OrcaConstants.HOOD_DOWN);
                hood.setPosition(hoodPos);

                // ABXY Manual Target Velocity Controls (Sets both Main & Top flywheels to targetRpm)
                boolean currentA = gamepad1.a || gamepad2.a;
                boolean currentB = gamepad1.b || gamepad2.b;
                boolean currentY = gamepad1.y || gamepad2.y;
                boolean currentX = gamepad1.x || gamepad2.x;

                if (currentA) {
                    targetRpm = 0.0;
                } else if (currentB) {
                    targetRpm = 1000.0;
                } else if (currentY && !lastY) {
                    targetRpm += 10.0;
                } else if (currentX && !lastX) {
                    targetRpm = Math.max(0.0, targetRpm - 10.0);
                }
                lastY = currentY;
                lastX = currentX;
                shooterMain.setVelocity(targetRpm);
                shooterTop.setVelocity(targetRpm);


                TurretAimController.AimStatus aim = turret.update();
                telemetry.addData("Turret servo command", "%.3f", aim.servoPosition);

                boolean spinShooter = gamepad1.right_trigger > 0.2 || gamepad2.right_trigger > 0.2;
                boolean intakeCmd = gamepad1.left_trigger > 0.2 || gamepad2.left_trigger > 0.2;

                if (spinShooter) {
//                    shooter.setIndependentTargetRpms(targetRpm, targetRpm);
                    intake.feedToShoot(); // Runs BOTH intake1 and intake2 forward to feed shooter
                } else if (intakeCmd) {
//                    shooter.stop();
                    intake.intakeIn(); // Runs ONLY intake1 forward
                } else {
//                    shooter.stop();
                    intake.stop();
                }

//                boolean readyToShoot = aim.aligned && shooter.isAtSpeed();

                telemetry.addData("Status", aim.statusText);
//                telemetry.addData("Ready to Shoot", readyToShoot ? "YES (ALIGNED & AT SPEED)" : "NO");
                if (aim.hasTarget) {
                    telemetry.addData("Locked Cluster", "%s (%d/4 tags)", aim.clusterName, aim.visibleTagCount);
                    telemetry.addData("Visible Tag IDs", aim.visibleTagIds);
                    telemetry.addData("Center tx / ty (deg)", "%.1f / %.1f", aim.centerTxDeg, aim.centerTyDeg);
                    telemetry.addData("Distance (in)", aim.distanceIn > 0
                            ? String.format("%.1f", aim.distanceIn) : "Unavailable");
                }
                telemetry.addData("Turret Angle (deg)", "%.1f", aim.turretAngleDeg);
                telemetry.addData("Hood Servo Position", "%.3f", hoodPos);
                telemetry.addLine("----------------------------------------");
                telemetry.addData("Manual Target Velocity", "%.0f RPM", targetRpm);
                telemetry.addData("Main Flywheel RPM", "%.0f / %.0f",
                        shooterMain.getVelocity(), spinShooter ? targetRpm : 0.0);
                telemetry.addData("Top Roller RPM", "%.0f / %.0f",
                        shooterTop.getVelocity(), spinShooter ? targetRpm : 0.0);
                telemetry.addData("Intake State", spinShooter ? "SHOOTING (Intake 1 & 2)" : (intakeCmd ? "INTAKE 1 ONLY" : "STOPPED"));
                telemetry.update();
                idle();
            }
        } finally {
            intake.stop();
//            shooter.stop();
            turret.stop();
        }
    }
}
