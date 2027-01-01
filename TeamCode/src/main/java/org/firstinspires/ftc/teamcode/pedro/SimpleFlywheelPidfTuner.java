package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.MotorControlAlgorithm;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

@TeleOp(name = "Simple Flywheel PIDF Tuner", group = "Tuning")
public class SimpleFlywheelPidfTuner extends LinearOpMode {
    private static final int SPEED_FLOOR = 1300;
    private static final double START_P = 3.0;
    private static final double START_F = 14.0;
    private static final int MAX_TARGET = (int) (RobotConstants.MAX_SHOOTER_RPM
            * RobotConstants.SHOOTER_TICKS_PER_REV / 600) * 10;

    private enum Gain { P, I, D, F }

    private static PIDFCoefficients adjusted(PIDFCoefficients current, Gain gain, double delta) {
        PIDFCoefficients next = new PIDFCoefficients(current.p, current.i, current.d, current.f,
                MotorControlAlgorithm.PIDF);
        switch (gain) {
            case P: next.p = Math.max(0, current.p + delta); break;
            case I: next.i = Math.max(0, current.i + delta); break;
            case D: next.d = Math.max(0, current.d + delta); break;
            case F: next.f = Math.max(0, current.f + delta); break;
        }
        return next;
    }

    private void showGains(String motor, PIDFCoefficients gains) {
        telemetry.addData(motor + " P/I/D/F", "%.4f / %.4f / %.4f / %.4f",
                gains.p, gains.i, gains.d, gains.f);
    }

    private enum Feed { OFF, LOAD, SHOOT }

    private DcMotor intake1, intake2;
    private Servo blocker;
    private int target = 1400; // Both motors drive the same shaft through 1:1 belts.
    private double shootingPower = 0.80;

    private void setFeed(Feed mode) {
        boolean shooting = mode == Feed.SHOOT;
        blocker.setPosition(shooting ? 0.61 : 0.23);
        intake1.setPower(shooting ? shootingPower : (mode == Feed.LOAD ? 0.70 : 0.0));
        intake2.setPower(shooting ? shootingPower : 0.0);
    }

    @Override
    public void runOpMode() {
        ShooterController shooter = new ShooterController(hardwareMap);
        PIDFCoefficients originalMain = shooter.getMainPidf();
        PIDFCoefficients originalTop = shooter.getTopPidf();
        double mainPeak = 0, secondPeak = 0;
        double mainMin = 0, secondMin = 0;
        double mainAmps = 0, secondAmps = 0;
        long lastCurrentRead = System.nanoTime() - 200_000_000L;
        intake1 = hardwareMap.get(DcMotor.class, "intake1");
        intake2 = hardwareMap.get(DcMotor.class, "intake2");
        intake1.setDirection(DcMotor.Direction.REVERSE);
        intake2.setDirection(DcMotor.Direction.REVERSE);
        blocker = hardwareMap.get(Servo.class, "blocker");
        // Preview only until the driver confirms a starting position.
        int hoodPercent = 50;
        boolean hoodLive = false;
        Feed feed = Feed.OFF;
        setFeed(feed);
        int burst = 0;
        Gain[] gains = Gain.values();
        int index = Gain.F.ordinal();
        boolean running = false;
        Gamepad current = new Gamepad();
        Gamepad previous = new Gamepad();

        TurretAimController aimController = new TurretAimController(
                hardwareMap, TurretAimController.AllianceTarget.RED_HIVES);
        telemetry.addLine("Red auto-aim starts on PLAY. Shooting remains manual.");
        telemetry.addLine("GP1: A spin up, B stop flywheels and feed. Gains restored on exit.");
        telemetry.addLine("Hold D-pad left to load or RT to shoot after spin-up.");
        telemetry.addLine("Hood: preview with D-pad up/down, X applies and enables live steps.");
        telemetry.addData("Shared target", "%d ticks/s | REV dual encoder", target);
        telemetry.addData("Base P/I/D/F at 12.3 V", "%.2f / 0 / 0 / %.2f", START_P, START_F);
        showGains("Original main", originalMain);
        showGains("Original top", originalTop);
        telemetry.update();
        waitForStart();
        if (isStopRequested()) return;
        current.copy(gamepad1);

        try {
            PIDFCoefficients trial = new PIDFCoefficients(START_P, 0, 0, START_F, MotorControlAlgorithm.PIDF);
            shooter.setBasePidf(trial);
            aimController.start();
            while (opModeIsActive()) {
                previous.copy(current);
                current.copy(gamepad1);
                boolean wasRunning = running;
                if (current.b) {
                    running = false;
                } else if (current.a && !previous.a && !current.start) {
                    running = true;
                    mainPeak = secondPeak = 0;
                }

                boolean shoot = current.right_trigger > 0.5;
                boolean load = current.dpad_left;
                if (!shoot && current.y && !previous.y) {
                    index = (index + 1) % gains.length;
                }
                Gain gain = gains[index];
                double step = gain == Gain.I || gain == Gain.D ? 0.01 : 0.1;
                if (current.left_trigger > 0.5) step /= 10;
                if (!shoot) {
                    int change = (current.right_bumper && !previous.right_bumper ? 1 : 0)
                            - (current.left_bumper && !previous.left_bumper ? 1 : 0);
                    if (current.dpad_right) {
                        shootingPower = Range.clip(shootingPower + change * 0.05, 0.0, 1.0);
                    } else if (change != 0 && !current.b) {
                        // Apply the same adjustment without discarding per-port calibration.
                        trial = adjusted(trial, gain, change * step);
                        shooter.setBasePidf(trial);
                        mainPeak = secondPeak = 0;
                    }

                    int direction = (current.dpad_up && !previous.dpad_up ? 1 : 0)
                            - (current.dpad_down && !previous.dpad_down ? 1 : 0);
                    if (!current.b && !load && !current.dpad_right) {
                        if (current.left_trigger > 0.5 && direction != 0) {
                            target = Range.clip(target + direction * 10, SPEED_FLOOR + 10, MAX_TARGET);
                            mainPeak = secondPeak = 0;
                        } else if (current.left_trigger < 0.1) {
                            hoodPercent = Range.clip(hoodPercent + direction, 0, 100);
                            boolean apply = current.x && !previous.x;
                            if (apply || (hoodLive && direction != 0)) {
                                shooter.setHoodPosition(hoodPercent / 100.0);
                                hoodLive = true;
                            }
                        }
                    }
                }

                int command = running ? target : 0;
                shooter.updateTicksPerSecond(command);
                double main = shooter.getMainTicks();
                double second = shooter.getSecondTicks();
                double actualTarget = shooter.getTargetTicks();
                boolean aboveFloor = actualTarget > 0 && main > SPEED_FLOOR && second > SPEED_FLOOR;
                // Include the sample that stopped a burst, even if the speed just dropped.
                if (feed == Feed.SHOOT && actualTarget > 0) {
                    mainMin = Math.min(mainMin, main);
                    secondMin = Math.min(secondMin, second);
                }
                // Require a new press after PLAY or a stop. Never restart a held feed.
                Feed next = Feed.OFF;
                if (!current.b) {
                    if (shoot && wasRunning && aboveFloor
                            && (feed == Feed.SHOOT || previous.right_trigger <= 0.5)) {
                        next = Feed.SHOOT;
                    } else if (!shoot && load && (feed == Feed.LOAD || !previous.dpad_left)) {
                        next = Feed.LOAD;
                    }
                }
                if (next != feed) {
                    feed = next;
                    setFeed(feed);
                    if (feed == Feed.SHOOT) {
                        burst++;
                        mainMin = main;
                        secondMin = second;
                    }
                }

                if (actualTarget > 0) {
                    mainPeak = Math.max(mainPeak, main - actualTarget);
                    secondPeak = Math.max(secondPeak, second - actualTarget);
                }
                long now = System.nanoTime();
                if (now - lastCurrentRead >= 200_000_000L) {
                    mainAmps = shooter.getMainAmps();
                    secondAmps = shooter.getSecondAmps();
                    lastCurrentRead = now;
                }

                TurretAimController.AimStatus aim = aimController.update();
                if (aim.connected && aim.hasTarget && Double.isFinite(aim.distanceIn) && aim.distanceIn > 0) {
                    telemetry.addData("Distance (camera to cluster, in)", "%.2f", aim.distanceIn);
                } else {
                    telemetry.addData("Distance (camera to cluster, in)", "N/A");
                }
                telemetry.addData("Target (ticks/s)", "Set %d | Active %.0f", target, actualTarget);
                telemetry.addData("Main (ticks/s)", "%.0f | Error %+.0f", main, actualTarget - main);
                telemetry.addData("Top (ticks/s)", "%.0f | Error %+.0f", second, actualTarget - second);
                telemetry.addData("Aim", "%s %s", aim.statusText, aim.clusterName);
                telemetry.addData("Turret command", "%.3f | %.1f deg estimated",
                        aim.servoPosition, aim.turretAngleDeg);
                telemetry.addData("Hood (D-pad up/down)", "%.2f | %s", hoodPercent / 100.0,
                        hoodLive ? "LIVE" : "Preview - X to apply");
                telemetry.addData("REV PIDF", "%s | %.2f V",
                        !shooter.validVoltage() ? "VOLTAGE FAULT" : actualTarget == 0 ? "OFF"
                                : shooter.isAtSpeed() ? "AT SPEED" : "RUN", shooter.getVoltage());
                telemetry.addData("Current (A)", "Main %.2f | Top %.2f", mainAmps, secondAmps);
                telemetry.addData("Peak overshoot", "Main %.0f | Top %.0f", mainPeak, secondPeak);
                showGains("Both base", trial);
                if (actualTarget > 0) {
                    telemetry.addData("Applied F (both)", "%.3f", shooter.getAppliedF());
                }
                telemetry.addData("Editing", "%s | step %.6f", gain, step);
                telemetry.addData("Feed", "%s | Both > %d ticks/s: %s", feed, SPEED_FLOOR,
                        aboveFloor ? "YES" : "NO");
                if (shoot && feed != Feed.SHOOT) {
                    telemetry.addLine("Release RT and press again once both motors exceed the minimum.");
                }
                telemetry.addData("Shoot power", "%.2f | Hold D-pad right + LB/RB -/+ 0.05", shootingPower);
                if (burst > 0) {
                    telemetry.addData("Burst minimum (ticks/s)", "#%d  Main %.0f | Top %.0f",
                            burst, mainMin, secondMin);
                }
                telemetry.addLine("GP1: A run/reset peaks | B stop wheels/feed | Y gain");
                telemetry.addLine("LB/RB -/+ gain | hold LT fine | LT + D-pad up/down +/-10 ticks/s");
                telemetry.update();
                sleep(10);
            }
        } finally {
            try {
                shooter.stop();
                setFeed(Feed.OFF);
                aimController.stop();
            } finally {
                shooter.setVelocityPidf(originalMain, originalTop);
            }
        }
    }
}
