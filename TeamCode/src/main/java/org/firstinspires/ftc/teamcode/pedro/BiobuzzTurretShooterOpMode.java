package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import java.util.Arrays;

@TeleOp(name = "BIOBUZZ Turret Aim & Distance Shooter", group = "BIOBUZZ")
public class BiobuzzTurretShooterOpMode extends LinearOpMode {
    private static final double MIN_HOOD_POSITION = 0.50;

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
        IntakeController intake = new IntakeController(hardwareMap);
        DistanceFilter filter = new DistanceFilter();

        try {
            intake.stop();
            turret.start();
            telemetry.addLine("Red Hives 30-37 | Shared 1:1 flywheel");
            telemetry.addLine("Either gamepad: A arms auto speed, B stops flywheels and feed.");
            telemetry.addLine("Hold RT to feed when ready, LT to collect. Hood tracks after PLAY.");
            telemetry.addLine("Either gamepad: D-pad up/down adjusts hood +/-0.01, X resets trim.");
            telemetry.addLine("D-pad left/right trims speed -/+10 ticks/s, Y resets speed trim.");
            telemetry.addData("Initial standby (ticks/s)", RobotConstants.AUTO_STANDBY_TICKS_PER_SECOND);
            telemetry.update();
            waitForStart();
            boolean armed = false;
            double hoodBase = Double.NaN;
            int trimSteps = 0;
            boolean hoodHeld = false;
            boolean previousA = gamepad1.a || gamepad2.a;
            double baseTicks = RobotConstants.AUTO_STANDBY_TICKS_PER_SECOND;
            int speedTrim = 0;
            boolean speedHeld = false;

            while (opModeIsActive()) {
                TurretAimController.AimStatus aim = turret.update();
                boolean live = aim.connected && aim.hasTarget
                        && Double.isFinite(aim.distanceIn) && aim.distanceIn > 0;
                double calibrated = live ? aim.distanceIn : Double.NaN;
                double distance = filter.update(calibrated, aim.clusterName,
                        turret.getLastCameraTimestamp(), System.nanoTime());
                boolean hasDistance = Double.isFinite(distance);
                boolean trackingHood = live && hasDistance;
                if (trackingHood) hoodBase = ShooterController.hoodForDistance(distance);

                boolean up = gamepad1.dpad_up || gamepad2.dpad_up;
                boolean down = gamepad1.dpad_down || gamepad2.dpad_down;
                if (gamepad1.x || gamepad2.x) {
                    trimSteps = 0;
                } else if (!hoodHeld && up != down) {
                    // Allow adjustment before the first lock without moving the hood at Play.
                    if (!Double.isFinite(hoodBase)) hoodBase = 0.54;
                    int minSteps = (int) Math.floor((MIN_HOOD_POSITION - hoodBase) * 100 + 1e-6);
                    int maxSteps = (int) Math.ceil((OrcaConstants.HOOD_DOWN - hoodBase) * 100 - 1e-6);
                    trimSteps = Math.max(minSteps, Math.min(maxSteps, trimSteps));
                    trimSteps = Math.max(minSteps, Math.min(maxSteps, trimSteps + (up ? 1 : -1)));
                }
                hoodHeld = up || down;
                if (Double.isFinite(hoodBase)) {
                    double position = hoodBase + trimSteps * 0.01;
                    if (position <= MIN_HOOD_POSITION && shooter.getHoodCommand() != MIN_HOOD_POSITION) {
                        // Reach the exact lower stop even inside the automatic jitter deadband.
                        shooter.setHoodPosition(MIN_HOOD_POSITION);
                    } else {
                        shooter.updateHoodCommand(Math.max(MIN_HOOD_POSITION,
                                Math.min(OrcaConstants.HOOD_DOWN, position)));
                    }
                }

                boolean arm = gamepad1.a || gamepad2.a;
                boolean stop = gamepad1.b || gamepad2.b;
                if (stop) {
                    armed = false;
                    baseTicks = RobotConstants.AUTO_STANDBY_TICKS_PER_SECOND;
                } else if (arm && !previousA) {
                    armed = true;
                }
                previousA = arm;

                boolean left = gamepad1.dpad_left || gamepad2.dpad_left;
                boolean right = gamepad1.dpad_right || gamepad2.dpad_right;
                if (gamepad1.y || gamepad2.y) {
                    speedTrim = 0;
                } else if (!speedHeld && left != right) {
                    // Keep even the lowest calibrated target above 1300 ticks/s.
                    speedTrim = Math.max(-100, Math.min(100, speedTrim + (left ? -10 : 10)));
                }
                speedHeld = left || right;

                // Hold the untrimmed base across vision gaps so trim is applied exactly once.
                if (armed && trackingHood) baseTicks = ShooterController.targetTicksForDistance(distance);
                // Sample both encoders even while the wheels coast down after B.
                shooter.updateTicksPerSecond(armed ? baseTicks + speedTrim : 0);

                boolean feed = gamepad1.right_trigger > 0.2 || gamepad2.right_trigger > 0.2;
                boolean ready = armed && trackingHood && aim.aligned && shooter.isAtSpeed();
                boolean collect = gamepad1.left_trigger > 0.2 || gamepad2.left_trigger > 0.2;
                String intakeState;
                if (feed && ready) {
                    intake.feedToShoot();
                    intakeState = "FEEDING";
                } else if (collect && !feed && !stop) {
                    intake.intakeIn();
                    intakeState = "COLLECTING";
                } else {
                    intake.stop();
                    intakeState = feed && armed ? "WAITING FOR AIM AND SPEED" : "STOPPED";
                }

                telemetry.addData("Flywheels (A arm / B stop)", !armed ? "OFF"
                        : !shooter.validVoltage() ? "VOLTAGE FAULT"
                        : trackingHood ? "AUTO" : "HOLDING SPEED");
                telemetry.addData("Speed base / trim (Y reset)", "%.0f / %+d", baseTicks, speedTrim);
                double targetTicks = shooter.getTargetTicks();
                double mainTicks = shooter.getMainTicks();
                double topTicks = shooter.getSecondTicks();
                telemetry.addData("Target (ticks/s)", "%.0f", targetTicks);
                telemetry.addData("Main (ticks/s)", "%.0f | Error %+.0f", mainTicks, targetTicks - mainTicks);
                telemetry.addData("Top (ticks/s)", "%.0f | Error %+.0f", topTicks, targetTicks - topTicks);
                telemetry.addData("Intake", intakeState);
                telemetry.addData("Aim", aim.statusText);
                telemetry.addData("Distance source", trackingHood ? "LIVE" : hasDistance ? "HELD" : "UNAVAILABLE");
                if (live) {
                    telemetry.addData("Raw / corrected (in)", "%.2f / %.2f",
                            aim.rawDistanceIn, calibrated);
                } else {
                    telemetry.addData("Raw / corrected (in)", "N/A");
                }
                if (hasDistance) {
                    telemetry.addData("Filtered distance (in)", "%.2f", distance);
                } else {
                    telemetry.addData("Filtered distance (in)", "N/A");
                }
                telemetry.addData("Ready to Shoot", ready ? "YES (ALIGNED & AT SPEED)" : "NO");
                if (aim.hasTarget) {
                    telemetry.addData("Locked Cluster", "%s (%d/4 tags)", aim.clusterName, aim.visibleTagCount);
                    telemetry.addData("Center tx / ty (deg)", "%.1f / %.1f", aim.centerTxDeg, aim.centerTyDeg);
                }
                telemetry.addData("Turret Angle (deg)", "%.1f", aim.turretAngleDeg);
                if (Double.isFinite(shooter.getHoodCommand())) {
                    telemetry.addData("Hood command", "%.3f | %s", shooter.getHoodCommand(),
                            trackingHood ? "TRACKING" : "HOLDING");
                    telemetry.addData("Hood base / trim (X reset)", "%.3f / %+.2f",
                            hoodBase, trimSteps * 0.01);
                } else {
                    telemetry.addData("Hood command", "Waiting for distance or D-pad up/down");
                }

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
