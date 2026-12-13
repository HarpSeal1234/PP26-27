package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.ivy.Command;

public class KpShooterCommands {
    private static final double DEFAULT_SPINUP_TIMEOUT_SECONDS = 3.0;
    private final KpShooter shooter;

    public KpShooterCommands(KpShooter shooter) {
        this.shooter = shooter;
    }

    public Command intakeOn() {
        return Command.build()
                .setStart(shooter::intakeOn)
                .setDone(() -> true);
    }

    public Command shoot() {
        return Command.build()
                .setStart(shooter::shoot)
                .setDone(() -> true);
    }

    public Command raiseFlower() {
        return Command.build()
                .setStart(shooter::raiseFlower)
                .setDone(() -> true);
    }

    public Command lowerFlower() {
        return Command.build()
                .setStart(shooter::lowerFlower)
                .setDone(() -> true);
    }

    public Command stopFlywheels() {
        return Command.build()
                .setStart(shooter::stopFlywheels)
                .setDone(() -> true);
    }

    public Command setTurretPosition(double position) {
        return Command.build()
                .setStart(() -> shooter.setTurretPosition(position))
                .setDone(() -> true);
    }

    public Command spinUp() {
        return spinUp(KpShooter.DEFAULT_MAIN_VELOCITY, KpShooter.DEFAULT_TOP_VELOCITY, DEFAULT_SPINUP_TIMEOUT_SECONDS);
    }

    public Command spinUp(double mainVelocity, double topVelocity) {
        return spinUp(mainVelocity, topVelocity, DEFAULT_SPINUP_TIMEOUT_SECONDS);
    }

    public Command spinUp(double mainVelocity, double topVelocity, double timeoutSeconds) {
        long timeoutNanos = (long) (timeoutSeconds * 1_000_000_000L);
        long[] spinStartTime = new long[1];

        return Command.build()
                .setStart(() -> {
                    spinStartTime[0] = System.nanoTime();
                    shooter.setVelocities(mainVelocity, topVelocity);
                })
                .setDone(() ->
                        (Math.abs(shooter.getMainVelocity() - mainVelocity) < 50
                                && Math.abs(shooter.getTopVelocity() - topVelocity) < 75)
                                || (System.nanoTime() - spinStartTime[0] >= timeoutNanos)
                );
    }

    public Command wait(double seconds) {
        long duration = (long) (seconds * 1_000_000_000L);
        long[] waitStartTime = new long[1];

        return Command.build()
                .setStart(() -> waitStartTime[0] = System.nanoTime())
                .setDone(() -> System.nanoTime() - waitStartTime[0] >= duration);
    }
}
