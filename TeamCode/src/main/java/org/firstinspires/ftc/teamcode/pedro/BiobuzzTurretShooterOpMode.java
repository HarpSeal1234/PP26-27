package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import java.util.Arrays;

@TeleOp(name = "BIOBUZZ Turret Aim & Distance Shooter", group = "BIOBUZZ")
public class BiobuzzTurretShooterOpMode extends LinearOpMode {

    private static final class DistanceFilter {
        private static final long HOLD_NS = 1_500_000_000L;
        private final double[] samples = new double[5];
        private final double[] sorted = new double[samples.length];
        private int count;
        private int next;
        private String cluster = "";
        private long lastValidNs;
        private double lastStamp = Double.NaN;
        private double filtered = Double.NaN;

        double update(double raw, String name, double stamp, long nowNs) {
            boolean valid = Double.isFinite(raw) && raw > 0 && Double.isFinite(stamp);
            if (nowNs - lastValidNs >= HOLD_NS || (valid && !cluster.equals(name))) {
                count = next = 0;
                filtered = Double.NaN;
            }
            if (!valid || stamp == lastStamp) return filtered;

            cluster = name;
            lastStamp = stamp;
            lastValidNs = nowNs;
            samples[next] = raw;
            next = (next + 1) % samples.length;
            count = Math.min(count + 1, samples.length);

            // Reject isolated jumps before smoothing the remaining frame-to-frame jitter.
            System.arraycopy(samples, 0, sorted, 0, count);
            Arrays.sort(sorted, 0, count);
            double median = (sorted[(count - 1) / 2] + sorted[count / 2]) / 2.0;
            filtered = count == 1 ? median : filtered + 0.35 * (median - filtered);
            return filtered;
        }
    }

    @Override
    public void runOpMode() {
        TurretAimController turret = new TurretAimController(
                hardwareMap, TurretAimController.AllianceTarget.RED_HIVES);
        ShooterController shooter = new ShooterController(hardwareMap);
        DistanceFilter filter = new DistanceFilter();

        try {
            turret.start();
            telemetry.addLine("Red Hives 30-37 | Shared 1:1 flywheel");
            telemetry.addLine("Hold either right trigger to spin. Release both to stop.");
            telemetry.addData("No target fallback (RPM)", RobotConstants.BASE_SHOOTER_RPM);
            telemetry.update();
            waitForStart();

            while (opModeIsActive()) {
                TurretAimController.AimStatus aim = turret.update();
                boolean live = aim.connected && aim.hasTarget
                        && Double.isFinite(aim.distanceIn) && aim.distanceIn > 0;
                double raw = live ? aim.distanceIn : Double.NaN;
                double distance = filter.update(raw, aim.clusterName,
                        turret.getLastCameraTimestamp(), System.nanoTime());
                boolean hasDistance = Double.isFinite(distance);
                double rpm = hasDistance ? shooter.calculateTargetRpm(distance)
                        : RobotConstants.BASE_SHOOTER_RPM;
                boolean spin = gamepad1.right_trigger > 0.2 || gamepad2.right_trigger > 0.2;
                if (spin) {
                    shooter.setTargetRpm(rpm);
                } else {
                    shooter.stop();
                }

                boolean ready = spin && live && aim.aligned && shooter.isAtSpeed();
                telemetry.addData("Aim", aim.statusText);
                telemetry.addData("Distance source", live ? "LIVE" : hasDistance ? "HELD" : "FALLBACK");
                if (live) {
                    telemetry.addData("Raw distance (in) / RPM", "%.2f / %.0f", raw,
                            shooter.calculateTargetRpm(raw));
                } else {
                    telemetry.addData("Raw distance (in) / RPM", "N/A");
                }
                if (hasDistance) {
                    telemetry.addData("Filtered distance (in) / RPM", "%.2f / %.0f", distance, rpm);
                } else {
                    telemetry.addData("Filtered distance (in) / RPM", "N/A");
                }
                telemetry.addData("Ready to Shoot", ready ? "YES (ALIGNED & AT SPEED)" : "NO");
                if (aim.hasTarget) {
                    telemetry.addData("Locked Cluster", "%s (%d/4 tags)", aim.clusterName, aim.visibleTagCount);
                    telemetry.addData("Center tx / ty (deg)", "%.1f / %.1f", aim.centerTxDeg, aim.centerTyDeg);
                }
                telemetry.addData("Turret Angle (deg)", "%.1f", aim.turretAngleDeg);
                telemetry.addData("Flywheel target (RPM)", "%.0f", shooter.getTargetRpm());
                telemetry.addData("Motor RPM (shooterMain / shooterTop)", "%.0f / %.0f", shooter.getCurrentMainRpm(), shooter.getCurrentSecondRpm());

                telemetry.update();
                idle();
            }
        } finally {
            shooter.stop();
            intake.stop();
            turret.stop();
        }
    }
}
