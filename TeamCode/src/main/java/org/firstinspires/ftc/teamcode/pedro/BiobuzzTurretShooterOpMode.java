package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "BIOBUZZ Turret Aim & Distance Shooter", group = "BIOBUZZ")
public class BiobuzzTurretShooterOpMode extends LinearOpMode {

    @Override
    public void runOpMode() {
        TurretAimController turret = new TurretAimController(
                hardwareMap, TurretAimController.AllianceTarget.RED_HIVES);
        ShooterController shooter = new ShooterController(hardwareMap);

        turret.start();

        try {
            telemetry.addLine("Turret & Dual-Roller PIDF Shooter initialized (Red Hives 30-37).");
            telemetry.addLine("Hold Right Trigger to spin flywheels.");
            telemetry.update();
            waitForStart();

            while (opModeIsActive()) {
                TurretAimController.AimStatus aim = turret.update();
                telemetry.addData("Turret servo command", "%.3f", aim.servoPosition);

                double targetMainRpm = shooter.calculateMainTargetRpm(aim.distanceIn);
                double targetTopRpm = shooter.calculateTopTargetRpm(targetMainRpm);
                boolean spinShooter = gamepad1.right_trigger > 0.2 || gamepad2.right_trigger > 0.2;

                if (spinShooter) {
                    shooter.setTargetMainRpm(targetMainRpm);
                } else {
                    shooter.stop();
                }

                boolean readyToShoot = aim.aligned && shooter.isAtSpeed();

                telemetry.addData("Status", aim.statusText);
                telemetry.addData("Ready to Shoot", readyToShoot ? "YES (ALIGNED & AT SPEED)" : "NO");
                if (aim.hasTarget) {
                    telemetry.addData("Locked Cluster", "%s (%d/4 tags)", aim.clusterName, aim.visibleTagCount);
                    telemetry.addData("Visible Tag IDs", aim.visibleTagIds);
                    telemetry.addData("Center tx / ty (deg)", "%.1f / %.1f", aim.centerTxDeg, aim.centerTyDeg);
                    telemetry.addData("Distance (in)", aim.distanceIn > 0
                            ? String.format("%.1f", aim.distanceIn) : "Unavailable");
                }
                telemetry.addData("Turret Angle (deg)", "%.1f", aim.turretAngleDeg);
                telemetry.addLine("----------------------------------------");
                telemetry.addData("Main Flywheel RPM", "%.0f / %.0f",
                        shooter.getCurrentMainRpm(), spinShooter ? targetMainRpm : 0.0);
                telemetry.addData("Top Roller RPM", "%.0f / %.0f",
                        shooter.getCurrentTopRpm(), spinShooter ? targetTopRpm : 0.0);
                telemetry.update();
                idle();
            }
        } finally {
            shooter.stop();
            turret.stop();
        }
    }
}
