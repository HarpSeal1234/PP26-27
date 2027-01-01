package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

@TeleOp(name = "BIOBUZZ 1111111", group = "BIOBUZZ")
public class autohood extends LinearOpMode {

    public DcMotorEx shooterMain = null;
    public DcMotorEx shooterTop = null;
    public Servo hood = null;

    private double hoodPos = OrcaConstants.HOOD_DOWN; // Default 0.6
    private double targetRpm = 1000.0;
    private boolean manualHoodOverride = false;
    private boolean manualVelocityOverride = false;

    // Single-click debounce flags
    private boolean lastDpadUp = false;
    private boolean lastDpadDown = false;
    private boolean lastX = false;
    private boolean lastY = false;

    // Main Flywheel PIDF Coefficients (from simple opmode)
    private final PIDFCoefficients mainPIDF = new PIDFCoefficients(4.0, 0.05, 0.00, 14.0);

    private static double rpmToTicksPerSec(double rpm) {
        return (rpm * RobotConstants.SHOOTER_TICKS_PER_REV) / 60.0;
    }

    @Override
    public void runOpMode() {
        TurretAimController turret = new TurretAimController(
                hardwareMap, TurretAimController.AllianceTarget.RED_HIVES);
        IntakeController intake = new IntakeController(hardwareMap);

        // ==========================================
        // MAIN FLYWHEEL (ENCODER PIDF FROM SIMPLE)
        // ==========================================
        shooterMain = hardwareMap.get(DcMotorEx.class, "shooterMain");
        shooterMain.setDirection(DcMotorEx.Direction.REVERSE);
        shooterMain.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooterMain.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, mainPIDF);
        shooterMain.setVelocity(0);

        // ==========================================
        // BACK FLYWHEEL (RUNS AT SAME POWER AS MAIN)
        // ==========================================
        shooterTop = hardwareMap.get(DcMotorEx.class, "shooterTop");
        shooterTop.setDirection(DcMotorSimple.Direction.FORWARD);
        shooterTop.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooterTop.setPower(0);

        hood = hardwareMap.get(Servo.class, "hood");
        hood.setPosition(hoodPos);

        turret.start();

        try {
            telemetry.addLine("Turret & Distance Shooter initialized.");
            telemetry.addLine("Right Trigger: Shoot (Spin Flywheels + Intake 1 & 2)");
            telemetry.addLine("Left Trigger: Intake 1 Only");
            telemetry.addLine("[A] Stop (0 RPM) | [B] Preset 1000 RPM | [Y] +10 RPM | [X] -10 RPM");
            telemetry.addLine("D-Pad Up/Down: Manual Hood adjust (0.52 to 0.60)");
            telemetry.update();
            waitForStart();

            while (opModeIsActive()) {
                TurretAimController.AimStatus aim = turret.update();

                // ==========================================
                // HOOD CONTROL: h(d) = 0.00156 * d + 0.4626
                // Default = 0.58 if camera does not detect
                // Bounded between HOOD_UP (0.52) & HOOD_DOWN (0.60)
                // ==========================================
                boolean currentDpadUp = gamepad1.dpad_up || gamepad2.dpad_up;
                boolean currentDpadDown = gamepad1.dpad_down || gamepad2.dpad_down;

                if (currentDpadUp && !lastDpadUp) {
                    hoodPos -= 0.01;
                    manualHoodOverride = true;
                } else if (currentDpadDown && !lastDpadDown) {
                    hoodPos += 0.01;
                    manualHoodOverride = true;
                }
                lastDpadUp = currentDpadUp;
                lastDpadDown = currentDpadDown;

                if (!manualHoodOverride) {
                    if (aim.hasTarget && aim.distanceIn > 0.0) {
                        hoodPos = (0.00156 * aim.distanceIn) + 0.4626;
                    } else {
                        hoodPos = 0.58; // Default when no target detected
                    }
                }
                hoodPos = Range.clip(hoodPos, OrcaConstants.HOOD_UP, OrcaConstants.HOOD_DOWN);
                hood.setPosition(hoodPos);

                // ==========================================
                // FLYWHEEL VELOCITY CONTROL: v(d) = 6.36 * d + 1046.6
                // ABXY Manual Overrides
                // ==========================================
                boolean currentA = gamepad1.a || gamepad2.a;
                boolean currentB = gamepad1.b || gamepad2.b;
                boolean currentY = gamepad1.y || gamepad2.y;
                boolean currentX = gamepad1.x || gamepad2.x;

                if (currentA) {
                    targetRpm = 0.0;
                    manualVelocityOverride = true;
                } else if (currentB) {
                    targetRpm = 1000.0;
                    manualVelocityOverride = true;
                } else if (currentY && !lastY) {
                    targetRpm += 10.0;
                    manualVelocityOverride = true;
                } else if (currentX && !lastX) {
                    targetRpm = Math.max(0.0, targetRpm - 10.0);
                    manualVelocityOverride = true;
                }
                lastY = currentY;
                lastX = currentX;

                if (!manualVelocityOverride && aim.hasTarget && aim.distanceIn > 0.0) {
                    targetRpm = (6.36 * aim.distanceIn) + 1046.6;
                }

                // ==========================================
                // FLYWHEELS & INTAKE CONTROLS
                // shooterTop is ALWAYS set to shooterMain.getPower() whenever the flywheel runs
                // ==========================================
                boolean spinShooter = gamepad1.right_trigger > 0.2 || gamepad2.right_trigger > 0.2;
                boolean intakeCmd = gamepad1.left_trigger > 0.2 || gamepad2.left_trigger > 0.2;

//                double currentFlywheelTargetRpm = spinShooter ? targetRpm : 0.0;
//                shooterMain.setVelocity(rpmToTicksPerSec(currentFlywheelTargetRpm));
                shooterMain.setVelocity(targetRpm);
                shooterTop.setPower(shooterMain.getPower()); // Top motor power mirrors main motor power continuously

                if (spinShooter) {
                    intake.feedToShoot();
                } else if (intakeCmd) {
                    intake.intakeIn();
                } else {
                    intake.stop();
                }

                // ==========================================
                // TELEMETRY
                // ==========================================
                telemetry.addData("Turret servo command", "%.3f", aim.servoPosition);
                telemetry.addData("Aim Status", aim.statusText);
                if (aim.hasTarget) {
                    telemetry.addData("Locked Cluster", "%s (%d/4 tags)", aim.clusterName, aim.visibleTagCount);
                    telemetry.addData("Visible Tag IDs", aim.visibleTagIds);
                    telemetry.addData("Center tx / ty (deg)", "%.1f / %.1f", aim.centerTxDeg, aim.centerTyDeg);
                    telemetry.addData("Distance (in)", "%.1f", aim.distanceIn);
                } else {
                    telemetry.addData("Camera Status", "NO TARGET DETECTED (Hood default: 0.58)");
                }
                telemetry.addData("Turret Angle (deg)", "%.1f", aim.turretAngleDeg);
                telemetry.addData("Hood Servo Position", "%.3f (%s)", hoodPos, manualHoodOverride ? "MANUAL" : (aim.hasTarget ? "CALCULATED" : "DEFAULT 0.58"));
                telemetry.addLine("----------------------------------------");
                telemetry.addData("Target Velocity", "%.0f RPM (%s)", targetRpm, manualVelocityOverride ? "MANUAL" : (aim.hasTarget ? "v(d) CALCULATED" : "DEFAULT"));
                telemetry.addData("Main Flywheel Actual RPM", "%.0f", (shooterMain.getVelocity() * 60.0) / RobotConstants.SHOOTER_TICKS_PER_REV);
                telemetry.addData("Main Applied Power", "%.2f", shooterMain.getPower());
                telemetry.addData("Top Roller Power (Mirrored)", "%.2f", shooterTop.getPower());
                telemetry.addData("Intake State", spinShooter ? "SHOOTING (Intake 1 & 2)" : (intakeCmd ? "INTAKE 1 ONLY" : "STOPPED"));
                telemetry.update();
                idle();
            }
        } finally {
            shooterMain.setVelocity(0);
            shooterTop.setPower(0);
            intake.stop();
            turret.stop();
        }
    }
}
