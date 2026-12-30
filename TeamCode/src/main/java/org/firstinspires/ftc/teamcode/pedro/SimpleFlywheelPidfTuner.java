package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.pedro.ShooterController.Gain;

@TeleOp(name = "Simple Flywheel PIDF Tuner", group = "Tuning")
public class SimpleFlywheelPidfTuner extends LinearOpMode {
    private static final int MAX_TARGET = (int) (RobotConstants.MAX_SHOOTER_RPM
            * RobotConstants.SHOOTER_TICKS_PER_REV / 600) * 10;

    private enum Feed { OFF, LOAD, SHOOT }

    private DcMotor intake1, intake2;
    private Servo blocker;
    private int target = 900; // Both motors drive the same shaft through 1:1 belts.
    private double shootingPower = 0.60;

    private void setFeed(Feed mode) {
        boolean shooting = mode == Feed.SHOOT;
        blocker.setPosition(shooting ? 0.61 : 0.23);
        intake1.setPower(shooting ? shootingPower : (mode == Feed.LOAD ? 0.70 : 0.0));
        intake2.setPower(shooting ? shootingPower : 0.0);
    }

    @Override
    public void runOpMode() {
        ShooterController shooter = new ShooterController(hardwareMap);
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
        int index = 0;
        boolean running = false;
        Gamepad current = new Gamepad();
        Gamepad previous = new Gamepad();

        TurretAimController aimController = new TurretAimController(
                hardwareMap, TurretAimController.AllianceTarget.RED_HIVES);
        telemetry.addLine("Red auto-aim starts on PLAY. Shooting remains manual.");
        telemetry.addLine("GP1: A spin up, B stop flywheels and feed. Gains reset each run.");
        telemetry.addLine("Hold D-pad left to load or RT to shoot after spin-up.");
        telemetry.addLine("Hood: preview with D-pad up/down, X applies and enables live steps.");
        telemetry.addData("Shared target", "%d ticks/s | Main encoder feedback", target);
        telemetry.update();
        waitForStart();
        if (isStopRequested()) return;
        current.copy(gamepad1);

        try {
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

                // Require a new press after PLAY or a stop. Never restart a held feed.
                boolean shoot = current.right_trigger > 0.5;
                boolean load = current.dpad_left;
                Feed next = Feed.OFF;
                if (!current.b) {
                    if (shoot && wasRunning && target > 0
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
                        mainMin = secondMin = Double.POSITIVE_INFINITY;
                    }
                }

                if (feed != Feed.SHOOT && current.y && !previous.y) {
                    index = (index + 1) % gains.length;
                }
                Gain gain = gains[index];
                double step = gain == Gain.KS ? 0.01 : 0.00005;
                if (current.left_trigger > 0.5) step /= 10;
                if (feed != Feed.SHOOT) {
                    int change = (current.right_bumper && !previous.right_bumper ? 1 : 0)
                            - (current.left_bumper && !previous.left_bumper ? 1 : 0);
                    if (current.dpad_right) {
                        shootingPower = Range.clip(shootingPower + change * 0.05, 0.0, 1.0);
                    } else if (change != 0) {
                        shooter.adjust(gain, change * step);
                        mainPeak = secondPeak = 0;
                    }

                    int direction = (current.dpad_up && !previous.dpad_up ? 1 : 0)
                            - (current.dpad_down && !previous.dpad_down ? 1 : 0);
                    if (!current.b && !load && !current.dpad_right) {
                        if (current.left_trigger > 0.5 && direction != 0) {
                            target = Range.clip(target + direction * 10, 0, MAX_TARGET);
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
                if (command > 0) {
                    mainPeak = Math.max(mainPeak, main - command);
                    secondPeak = Math.max(secondPeak, second - command);
                }
                if (feed == Feed.SHOOT) {
                    mainMin = Math.min(mainMin, main);
                    secondMin = Math.min(secondMin, second);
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
                telemetry.addData("Feedback (ticks/s)", "Set %d | Main %.0f | Error %+.0f",
                        target, main, command - main);
                telemetry.addData("Aim", "%s %s", aim.statusText, aim.clusterName);
                telemetry.addData("Turret command", "%.3f | %.1f deg estimated",
                        aim.servoPosition, aim.turretAngleDeg);
                telemetry.addData("Hood (D-pad up/down)", "%.2f | %s", hoodPercent / 100.0,
                        hoodLive ? "LIVE" : "Preview - X to apply");
                telemetry.addData("Shared drive", "%s | %.2f V | power %.3f",
                        !shooter.validVoltage() ? "VOLTAGE FAULT" : command > 0 ? "RUN" : "OFF",
                        shooter.getVoltage(), shooter.getPower());
                telemetry.addData("Diagnostic (ticks/s)", "Top %.0f | Main - top %+.0f", second, main - second);
                telemetry.addData("Current (A)", "Main %.2f | Top %.2f", mainAmps, secondAmps);
                telemetry.addData("Peak overshoot", "Main %.0f | Top %.0f", mainPeak, secondPeak);
                telemetry.addData("Gains", "kV %.6f | kP %.6f | kS %.3f",
                        shooter.getKV(), shooter.getKP(), shooter.getKS());
                telemetry.addData("Editing", "%s | step %.6f", gain, step);
                telemetry.addData("Feed", "%s | Hold D-pad left to load, RT to shoot", feed);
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
            shooter.stop();
            setFeed(Feed.OFF);
            aimController.stop();
        }
    }
}
