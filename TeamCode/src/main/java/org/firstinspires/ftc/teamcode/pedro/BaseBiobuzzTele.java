package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
@Disabled
public abstract class BaseBiobuzzTele extends LinearOpMode {
    private final TurretAimController.AllianceTarget allianceTarget;
    private final String allianceLabel;

    protected BaseBiobuzzTele(
            TurretAimController.AllianceTarget allianceTarget, String allianceLabel) {
        this.allianceTarget = allianceTarget;
        this.allianceLabel = allianceLabel;
    }

    @Override
    public void runOpMode() {
        TurretAimController turret = new TurretAimController(hardwareMap, allianceTarget);
        ShooterController shooter = new ShooterController(hardwareMap);
        IntakeController intake = new IntakeController(hardwareMap);

        turret.start();

        try {
            telemetry.addData("Alliance", allianceLabel);
            telemetry.addLine("RT = Spin & Auto-Shoot | LT = Intake | B = Eject | RB = Force Feed");
            telemetry.update();
            waitForStart();

            while (opModeIsActive()) {
                TurretAimController.AimStatus aim = turret.update();

                boolean shootCmd = gamepad1.right_trigger > 0.2 || gamepad2.right_trigger > 0.2;
                boolean intakeCmd = gamepad1.left_trigger > 0.2 || gamepad2.left_trigger > 0.2;
                boolean ejectCmd = gamepad1.b || gamepad2.b;
                boolean forceFeedCmd = gamepad1.right_bumper || gamepad2.right_bumper;

                boolean live = aim.connected && aim.hasTarget
                        && Double.isFinite(aim.distanceIn) && aim.distanceIn > 0;
                if (shootCmd) {
                    shooter.setVelocityForDistance(live ? aim.distanceIn : Double.NaN);
                } else {
                    shooter.stop();
                }

                boolean readyToShoot = shootCmd && live && aim.aligned && shooter.isAtSpeed();

                if (ejectCmd) {
                    intake.eject();
                } else if (forceFeedCmd || (shootCmd && readyToShoot)) {
                    intake.feedToShoot();
                } else if (intakeCmd) {
                    intake.intakeIn();
                } else {
                    intake.stop();
                }

                telemetry.addData("Alliance", allianceLabel);
                telemetry.addData("Status", aim.statusText);
                telemetry.addData("Ready to Shoot", readyToShoot ? "YES (FIRING)" : "NO");
                if (aim.hasTarget) {
                    telemetry.addData("Locked Cluster", "%s (%d/4 tags)", aim.clusterName, aim.visibleTagCount);
                    telemetry.addData("Center tx / ty (deg)", "%.1f / %.1f", aim.centerTxDeg, aim.centerTyDeg);
                    telemetry.addData("Distance (in)", aim.distanceIn > 0
                            ? String.format("%.1f", aim.distanceIn) : "Unavailable");
                }
                telemetry.addData("Turret Angle (deg)", "%.1f", aim.turretAngleDeg);
                telemetry.addLine("----------------------------------------");
                if (Double.isFinite(shooter.getHoodCommand())) {
                    telemetry.addData("Last hood command", "%.3f", shooter.getHoodCommand());
                }
                telemetry.addData("Flywheel target (RPM)", "%.0f", shooter.getTargetRpm());
                telemetry.addData("Motor RPM (shooterMain / shooterTop)", "%.0f / %.0f",
                        shooter.getCurrentMainRpm(), shooter.getCurrentSecondRpm());
                telemetry.update();
                idle();
            }
        } finally {
            intake.stop();
            shooter.stop();
            turret.stop();
        }
    }
}
