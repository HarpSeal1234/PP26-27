package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.ivy.Command;

public class ShooterCommands {
    private static final double DEFAULT_SPINUP_TIMEOUT_SECONDS = 3;
    private final Shooter shooter;
    public ShooterCommands(Shooter shooter) {
        this.shooter = shooter;
    }
    public Command intakeOn() {
        return Command.build()
                .setStart(() -> shooter.intakeOn())
                .setDone(() -> true);
    }

    public Command shoot() {
        return Command.build()
                .setStart(() -> shooter.shoot())
                .setDone(() -> true);
    }

    public Command raiseFlower() {
        return Command.build()
                .setStart(() -> shooter.raiseFlower())
                .setDone(() -> true);
    }

    public Command lowerFlower() {
        return Command.build()
                .setStart(() -> shooter.lowerFlower())
                .setDone(() -> true);
    }

    public Command stopFlywheels() {
        return Command.build()
                .setStart(() -> shooter.stopFlywheels())
                .setDone(() -> true);
    }

    public Command setTurretPosition(double position) {
        return Command.build()
                .setStart(() -> shooter.setTurretPosition(position))
                .setDone(() -> true);
    }

    public Command spinUp(double ticksPerSecond) {
        return spinUp(ticksPerSecond, DEFAULT_SPINUP_TIMEOUT_SECONDS);
    }

    public Command spinUp(double ticksPerSecond, double timeoutSeconds) {
        long timeoutNanos = (long) (timeoutSeconds * 1_000_000_000L);
        long[] spinStartTime = new long[1];
        return Command.build()
                .setStart(() -> {
                    spinStartTime[0] = System.nanoTime();
                    shooter.flywheel.updateTicksPerSecond(ticksPerSecond);
                })
                .setDone(() -> {
                    shooter.flywheel.refreshFeedback();
                    return shooter.flywheel.isAtSpeed()
                            || System.nanoTime() - spinStartTime[0] >= timeoutNanos;
                });
    }

    public Command wait(double seconds) {
        long duration = (long) (seconds * 1_000_000_000L);
        long[] waitStartTime = new long[1];

        return Command.build()
                .setStart(() -> waitStartTime[0] = System.nanoTime())
                .setDone(() -> System.nanoTime() - waitStartTime[0] >= duration);
    }
}

