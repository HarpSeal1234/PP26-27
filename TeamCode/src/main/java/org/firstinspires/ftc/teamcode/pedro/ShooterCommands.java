package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.ivy.Command;

public class ShooterCommands {
    private final Shooter shooter;
    private long startTime;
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
        return Command.build()
                .setStart(() -> {
                    shooter.setMainVelocity(mainVelocity);
                    shooter.setTopVelocity(topVelocity);
                })
                .setDone(() ->
                        Math.abs(shooter.shooterMain.getVelocity() - mainVelocity) < 50 &&
                                Math.abs(shooter.shooterTop.getVelocity() - topVelocity) < 50
                );
    }
    public Command wait(double seconds) {
        long duration = (long) (seconds * 1_000_000_000L);

        return Command.build()
                .setStart(() -> startTime = System.nanoTime())
                .setDone(() -> System.nanoTime() - startTime >= duration);
    }
}

