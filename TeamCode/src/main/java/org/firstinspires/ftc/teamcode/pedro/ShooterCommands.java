package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.ivy.Command;

public class ShooterCommands {
    private static final double DEFAULT_SPINUP_TIMEOUT_SECONDS = 1.5;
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

   /* public Command spinUp(double velocity) {
        return Command.build()
                .setStart(() -> shooter.spinUp())
                .setDone(() -> true);
    }*/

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

    public Command spinUp(double mainVelocity, double topVelocity) {
        return spinUp(mainVelocity, topVelocity, DEFAULT_SPINUP_TIMEOUT_SECONDS);
    }

    public Command spinUp(double mainVelocity, double topVelocity, double timeoutSeconds) {
        long timeoutNanos = (long) (timeoutSeconds * 1_000_000_000L);
        long[] spinStartTime = new long[1];

        return Command.build()
                .setStart(() -> {
                    spinStartTime[0] = System.nanoTime();
                    shooter.setMainVelocity(mainVelocity);
                    shooter.setTopVelocity(topVelocity);
                })
                .setDone(() ->
                        (Math.abs(shooter.shooterMain.getVelocity() - mainVelocity) < 50 &&
                                Math.abs(shooter.shooterTop.getVelocity() - topVelocity) < 75)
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

