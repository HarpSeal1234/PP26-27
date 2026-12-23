
package org.firstinspires.ftc.teamcode.pedro;

public final class KpFlywheelController {

    private KpFlywheelController() {
        // Utility class
    }

    public static double calculateOutputVoltage(
            double target,
            double velocity,
            double kV,
            double kP,
            double kS) {

        if (target <= 0) {
            return 0;
        }

        double error = target - velocity;

        return (kV * target)
                + (kP * error)
                + kS;
    }

    public static double calculatePower(
            double target,
            double velocity,
            double kV,
            double kP,
            double kS,
            double batteryVoltage) {

        if (target <= 0 || batteryVoltage <= 0) {
            return 0;
        }

        double outputVoltage = calculateOutputVoltage(
                target,
                velocity,
                kV,
                kP,
                kS
        );

        return Math.max(0.0,
                Math.min(1.0, outputVoltage / batteryVoltage));
    }
}
