package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.pedropathing.tuning.autotune.Procedure;
import com.pedropathing.tuning.autotune.Tuner;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.pedro.procedures.PinpointTuner;

public class Constants {
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set(RobotConstants.FRONT_LEFT_MOTOR_NAME);
        c.frontRightName.set(RobotConstants.FRONT_RIGHT_MOTOR_NAME);
        c.backLeftName.set(RobotConstants.BACK_LEFT_MOTOR_NAME);
        c.backRightName.set(RobotConstants.BACK_RIGHT_MOTOR_NAME);
        c.frontLeftDirection.set(RobotConstants.LEFT_DRIVE_DIRECTION);
        c.frontRightDirection.set(RobotConstants.RIGHT_DRIVE_DIRECTION);
        c.backLeftDirection.set(RobotConstants.LEFT_DRIVE_DIRECTION);
        c.backRightDirection.set(RobotConstants.RIGHT_DRIVE_DIRECTION);
    });

    @Tuner
    public static Procedure pinpointTuner() {
        return new PinpointTuner();
    }

    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set(RobotConstants.PINPOINT_NAME);
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(1.7599895807701773);
        c.yPodOffset.set(-7.482501653235729);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    /*public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.41629520186234964);
                Controller secondaryTranslationalForward = Controller.proportional(0.1538099534754779);
                Controller primaryTranslationalLateral = Controller.proportional(0.716160680348464);
                Controller secondaryTranslationalLateral = Controller.proportional(0.2646022352229428);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.014661463392774214));
                c.brake.set(Controller.proportionalFeedforward(0.012462243883858082));

                c.headingFeedback.set(Controller.proportional(6.84445324336243));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.06766714170309901, 0.004864695870259605));

                c.linearBrakeCoefficients.set(Matrix.diag(0.10665026612211762, 0.08515182916761822));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0014984554016276245, 0.0013900808362520445));

                c.maxAchievableForwardVelocity.set(71.88304851646595);
                c.maxAchievableStrafeVelocity.set(55.13963371197052);
                c.naturalForwardDeceleration.set(37.74835693681988);
                c.naturalStrafeDeceleration.set(73.43466124654398);
            }
    );
*/
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.41712985865018387);
                Controller secondaryTranslationalForward = Controller.proportional(0.15411833685614257);
                Controller primaryTranslationalLateral = Controller.proportional(0.6870609912360577);
                Controller secondaryTranslationalLateral = Controller.proportional(0.25385067765392216);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.01317609170108715));
                c.brake.set(Controller.proportionalFeedforward(0.011199677945924077));

                c.headingFeedback.set(Controller.proportional(6.648194632271487));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.06948266220700676, 0.0042657284535740575));

                c.linearBrakeCoefficients.set(Matrix.diag(0.09085562910137422, 0.08332313467046687));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0017828724865305353, 0.001461128093424347));

                c.maxAchievableForwardVelocity.set(80.41922197173287);
                c.maxAchievableStrafeVelocity.set(60.279734532290014);
                c.naturalForwardDeceleration.set(40.6209870323625);
                c.naturalStrafeDeceleration.set(83.93142412140674);
            }
    );

    public static Follower create(HardwareMap h) {
        // return new Follower(Drivetrain, Localizer, Foresight);
        return new Follower(
                new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }

}