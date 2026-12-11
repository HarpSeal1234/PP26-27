package org.firstinspires.ftc.teamcode.pedro;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import java.util.function.BooleanSupplier;

@Autonomous(name = "Auto Red Conditional", group = "Autonomous")
public class AutoRedConditional extends OpMode {
    private Follower follower;
    private Shooter shooter;
    private ShooterCommands shooterCommands;
    private Limelight3A limelight;

    private static final long TAG_LATCH_WINDOW_NANOS = 750_000_000L;

    private boolean audienceTagsVisible;
    private boolean scoringTagsVisible;
    private boolean audienceVisibleAfterOpening;
    private boolean scoringVisibleAfterShoot2;
    private boolean cameraFrameValid;
    private double lastCameraTimestamp = Double.NaN;
    private long lastFrameNanos;
    private long lastAudienceSeenNanos;
    private long lastScoringSeenNanos;

    private final PoseFactory p = PoseFactory.degrees();
    private final Pose startPose = p.of(55, 10, 90);
    private final Pose gp1_cp = p.of(23, 24.5, 130);
    private final Pose gp1_start = p.of(9.2, 15, 270);
    private final Pose gp1_end = p.of(9.2, 12.3, 270);
    private final Pose shoot_pose_2_cp = p.of(36.5, 20.5, 130);
    private final Pose shoot_pose_2 = p.of(57, 10, 90);
    private final Pose gp2_cp = p.of(52.5, 41, 130);
    private final Pose gp2_start = p.of(25, 47, 180);
    private final Pose gp2_end = p.of(13.7, 47, 180);
    private final Pose gp2_end2 = p.of(18, 47, 180);
    private final Pose shoot_pose_3_cp = p.of(25, 20, 130);
    private final Pose shoot_pose_3 = p.of(56, 10, 90);

    private final Pose grab1start = p.of(25, 47, 180);
    private final Pose grab1startControl1 = p.of(50.0752, 43.2982, 0);
    private final Pose grab1end = p.of(13.7, 47, 180);
    private final Pose grab1end2 = p.of(19.5002, 47, 180);
    private final Pose shoot3curve = p.of(21.1146, 121.674, -78.4913);
    private final Pose shoot3curveControl1 = p.of(29.071, 82.5975, 0);
    private final Pose parkPose = p.of(47.0805, 127.2337, 90);
    private final Pose parkControl1 = p.of(50.4986, 116.1756, 0);

    public Path gp1_curve() {
        return Paths.curve(startPose, gp1_cp, gp1_start)
                .linear(startPose, gp1_start)
                .with(Constants.foresightConfig.maxPathSpeed.at(0.75));
    }

    public Path gp1() {
        return Paths.line(gp1_start, gp1_end)
                .constant(gp1_start)
                .with(Constants.foresightConfig.maxPathSpeed.at(0.35));
    }

    public Path shoot2() {
        return Paths.curve(gp1_end, shoot_pose_2_cp, shoot_pose_2)
                .linear(gp1_end, shoot_pose_2)
                .with(Constants.foresightConfig.maxPathSpeed.at(0.75));
    }

    public Path gp2_curve() {
        return Paths.curve(shoot_pose_2, gp2_cp, gp2_start)
                .linear(shoot_pose_2, gp2_start)
                .with(Constants.foresightConfig.maxPathSpeed.at(0.75));
    }

    public Path gp2() {
        return Paths.line(gp2_start, gp2_end)
                .constant(gp2_start)
                .with(Constants.foresightConfig.maxPathSpeed.at(0.35));
    }

    public Path gp2_2() {
        return Paths.line(gp2_end, gp2_end2)
                .constant(gp2_end2)
                .with(Constants.foresightConfig.maxPathSpeed.at(0.4));
    }

    public Path shoot3() {
        return Paths.curve(gp2_end2, shoot_pose_3_cp, shoot_pose_3)
                .linear(gp2_end2, shoot_pose_3)
                .with(Constants.foresightConfig.maxPathSpeed.at(0.75));
    }

    public Path grab1start() {
        return Paths.curve(startPose, grab1startControl1, grab1start)
                .linear(startPose, grab1start)
                .with(Constants.foresightConfig.maxPathSpeed.at(0.75));
    }

    public Path grab1end() {
        return Paths.line(grab1start, grab1end).tangent()
                .with(Constants.foresightConfig.maxPathSpeed.at(0.35));
    }

    public Path grab1end2() {
        return Paths.line(grab1end, grab1end2).reverseTangent()
                .with(Constants.foresightConfig.maxPathSpeed.at(0.5));
    }

    public Path shoot3curve() {
        return Paths.curve(grab1end2, shoot3curveControl1, shoot3curve).reverseTangent()
                .with(Constants.foresightConfig.maxPathSpeed.at(0.75));
    }

    private Path gp2ToAlternateShoot() {
        return Paths.line(gp2_end, grab1end2).reverseTangent()
                .with(Constants.foresightConfig.maxPathSpeed.at(0.75));
    }

    public Path park() {
        return Paths.curve(shoot3curve, parkControl1, parkPose)
                .linear(shoot3curve, parkPose);
    }

    private void observeRedTags() {
        cameraFrameValid = false;
        if (limelight == null || !limelight.isConnected()) {
            audienceTagsVisible = false;
            scoringTagsVisible = false;
            return;
        }

        LLResult result = limelight.getLatestResult();
        long now = System.nanoTime();
        long maxAgeNanos = RobotConstants.MAX_FRAME_AGE_MS * 1_000_000L;
        if (result == null || result.getPipelineIndex() != RobotConstants.APRILTAG_PIPELINE
                || result.getStaleness() >= RobotConstants.MAX_FRAME_AGE_MS
                || !Double.isFinite(result.getTimestamp())) {
            audienceTagsVisible = false;
            scoringTagsVisible = false;
            return;
        }

        cameraFrameValid = true;
        if (result.getTimestamp() == lastCameraTimestamp) {
            if (now - lastFrameNanos >= maxAgeNanos) {
                audienceTagsVisible = false;
                scoringTagsVisible = false;
                cameraFrameValid = false;
            }
            return;
        }

        audienceTagsVisible = false;
        scoringTagsVisible = false;
        for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
            int id = tag.getFiducialId();
            scoringTagsVisible |= id >= 30 && id <= 33;
            audienceTagsVisible |= id >= 34 && id <= 37;
        }
        if (audienceTagsVisible) {
            lastAudienceSeenNanos = now;
        }
        if (scoringTagsVisible) {
            lastScoringSeenNanos = now;
        }

        lastCameraTimestamp = result.getTimestamp();
        lastFrameNanos = now;
    }

    private boolean isRedHiveCurrentlyUp() {
        long now = System.nanoTime();
        boolean audienceUp = audienceTagsVisible
                || (lastAudienceSeenNanos > 0 && now - lastAudienceSeenNanos <= TAG_LATCH_WINDOW_NANOS);
        boolean scoringUp = scoringTagsVisible
                || (lastScoringSeenNanos > 0 && now - lastScoringSeenNanos <= TAG_LATCH_WINDOW_NANOS);
        return audienceUp || scoringUp;
    }

    private Command captureOpeningTagState() {
        return Command.build()
                .setStart(() -> audienceVisibleAfterOpening = isRedHiveCurrentlyUp())
                .setDone(() -> true);
    }

    private Command captureShoot2TagState() {
        return Command.build()
                .setStart(() -> scoringVisibleAfterShoot2 = isRedHiveCurrentlyUp())
                .setDone(() -> true);
    }

    private Command chooseRoute(BooleanSupplier chooseCurrent, Command currentRoute, Command alternateRoute) {
        Command[] selected = new Command[1];
        return Command.build()
                .setStart(() -> {
                    selected[0] = chooseCurrent.getAsBoolean() ? currentRoute : alternateRoute;
                    selected[0].start();
                })
                .setExecute(() -> selected[0].execute())
                .setDone(() -> selected[0].done())
                .setEnd(endCondition -> selected[0].end(endCondition));
    }

    private Command autoRoutine() {
        Command routeAfterShoot2 = sequential(
                parallel(follow(follower, gp2_curve()), shooterCommands.intakeOn()),
                follow(follower, gp2()),
                shooterCommands.wait(0.6),
                chooseRoute(
                        () -> scoringVisibleAfterShoot2,
                        sequential(
                                follow(follower, gp2_2()),
                                follow(follower, shoot3()),
                                shooterCommands.shoot(),
                                shooterCommands.wait(1.0)
                        ),
                        sequential(
                                follow(follower, gp2ToAlternateShoot()),
                                follow(follower, shoot3curve()),
                                shooterCommands.shoot(),
                                shooterCommands.wait(1.0),
                                follow(follower, park())
                        )
                )
        );

        Command gp1ThenCheckRoute = sequential(
                parallel(follow(follower, gp1_curve()), shooterCommands.intakeOn()),
                follow(follower, gp1()),
                shooterCommands.wait(0.4),
                follow(follower, shoot2()),
                shooterCommands.shoot(),
                shooterCommands.wait(1.0),
                captureShoot2TagState(),
                shooterCommands.lowerFlower(),
                routeAfterShoot2
        );

        Command skipToGp2AlternateRoute = sequential(
                parallel(follow(follower, grab1start()), shooterCommands.intakeOn()),
                follow(follower, grab1end()),
                shooterCommands.wait(0.6),
                follow(follower, grab1end2()),
                follow(follower, shoot3curve()),
                shooterCommands.shoot(),
                shooterCommands.wait(1.0),
                follow(follower, park())
                // Next flower path and follow-up shot await its coordinates.
        );

        return sequential(
                parallel(shooterCommands.spinUp(1050, 1280)),
                shooterCommands.shoot(),
                shooterCommands.wait(1.0),
                shooterCommands.wait(2.0),
                captureOpeningTagState(),
                chooseRoute(
                        () -> audienceVisibleAfterOpening,
                        gp1ThenCheckRoute,
                        skipToGp2AlternateRoute
                )
        );
    }

    @Override
    public void init() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);
        follower.update();

        shooter = new Shooter(hardwareMap);
        shooterCommands = new ShooterCommands(shooter);
        limelight = hardwareMap.get(Limelight3A.class, RobotConstants.LIMELIGHT_NAME);
        limelight.setPollRateHz(RobotConstants.LIMELIGHT_POLL_RATE_HZ);
        limelight.pipelineSwitch(RobotConstants.APRILTAG_PIPELINE);
        limelight.start();
    }

    @Override
    public void start() {
        lastAudienceSeenNanos = 0L;
        lastScoringSeenNanos = 0L;
        schedule(autoRoutine());
    }

    @Override
    public void loop() {
        follower.update();
        observeRedTags();
        Scheduler.execute();

        telemetry.addData("Audience tags visible", audienceTagsVisible);
        telemetry.addData("Scoring tags visible", scoringTagsVisible);
        telemetry.addData("Audience tags after opening shot", audienceVisibleAfterOpening);
        telemetry.addData("Scoring tags after shoot2", scoringVisibleAfterShoot2);
        telemetry.addData("Camera frame valid", cameraFrameValid);
        telemetry.update();
    }

    @Override
    public void stop() {
        if (limelight != null) {
            limelight.stop();
        }
    }
}
