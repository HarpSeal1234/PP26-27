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

@Autonomous(name = "Auto Blue Conditional Kp", group = "Autonomous")
public class AutoBlueConditionalKp extends OpMode {
    private Follower follower;
    private KpShooter kpShooter;
    private KpShooterCommands kpShooterCommands;
    private TurretAimController aimController;
    private Limelight3A limelight;

    private static final double OPPOSITE_HIVE_X = 46.5;
    private static final double OPPOSITE_HIVE_Y = 0.0;
    private static final double SEAM_GUARD_MARGIN = 0.006;

    // Matches UpdatedTeleOp_Cam gamepad2.dpad_left preset
    private static final double SHOOT_MAIN_VELOCITY = KpShooter.DEFAULT_MAIN_VELOCITY + 20.0;
    private static final double SHOOT_TOP_VELOCITY = KpShooter.DEFAULT_TOP_VELOCITY + 20.0;

    private boolean limelightConnected;
    private boolean goalDetected;
    private boolean audienceTagsVisible;
    private boolean scoringTagsVisible;
    private boolean scoringTagsVisibleAtShoot2;
    private boolean scoringTagFrameValidAtShoot2;
    private boolean cameraFrameValid;
    private int goalTagCount;
    private String detectedGoalTagIds = "None";
    private String cameraStatus = "INITIALIZED";
    private String turretAimStatus = "CENTERED";
    private double limelightDistanceIn = -1.0;
    private double limelightFloorDistanceIn = -1.0;
    private double lastAvgBlueTyDeg = Double.NaN;
    private double lastAimTxDeg = Double.NaN;
    private String lastAimClusterName = "None";
    private double lastCameraTimestamp = Double.NaN;
    private long lastFrameNanos;

    private final PoseFactory p = PoseFactory.degrees();
    private final Pose startPose = p.of(55, 10, 90);
    private final Pose gp1_cp = p.of(23, 24.5, 130);
    private final Pose gp1_start = p.of(9.1, 15, 270);
    private final Pose gp1_end = p.of(9.1, 12.3, 270);
    private final Pose shoot_pose_2_cp = p.of(36.5, 20.5, 130);
    private final Pose shoot_pose_2 = p.of(57, 10, 90);
    private final Pose gp2_cp = p.of(52.5, 41, 130);
    private final Pose gp2_start = p.of(25, 47, 180);
    private final Pose gp2_end = p.of(13.7, 47, 180);
    private final Pose gp2_end2 = p.of(19.5002, 47, 180);

    private final Pose grab1startControl1 = p.of(50.0752, 43.2982, 0);
    private final Pose shoot3curve = p.of(47, 119, 90);
    private final Pose shoot3curveControl1 = p.of(16.774, 83.7766, 0);
    private final Pose shoot3FromGp2StartControl = p.of(25, 83.8, 0);
    private final Pose graboFlower = p.of(47, 130, 90);
    private final Pose graboFlower2 = p.of(47, 120, 90);
    private final Pose parkPose = p.of(12.5599, 92.3057, 0);
    private final Pose parkControl1 = p.of(29.6477, 96.3947, 0);

    private final double shoot3TurretPos = calculateServoPositionForTarget(
            shoot3curve, OPPOSITE_HIVE_X, OPPOSITE_HIVE_Y, RobotConstants.SERVO_FORWARD_0_POS
    );
    private final double graboFlower2TurretPos = calculateServoPositionForTarget(
            graboFlower2, OPPOSITE_HIVE_X, OPPOSITE_HIVE_Y, shoot3TurretPos
    );

    public Path gp1_curve() {
        return Paths.curve(startPose, gp1_cp, gp1_start)
                .linear(startPose, gp1_start)
                .with(Constants.foresightConfig.maxPathSpeed.at(0.85));
    }

    public Path gp1() {
        return Paths.line(gp1_start, gp1_end)
                .constant(gp1_start)
                .with(Constants.foresightConfig.maxPathSpeed.at(0.35));
    }

    public Path shoot2() {
        return Paths.curve(gp1_end, shoot_pose_2_cp, shoot_pose_2)
                .linear(gp1_end, shoot_pose_2)
                .with(Constants.foresightConfig.maxPathSpeed.at(0.85));
    }

    public Path gp2_curve() {
        return Paths.curve(shoot_pose_2, gp2_cp, gp2_start)
                .linear(shoot_pose_2, gp2_start)
                .with(Constants.foresightConfig.maxPathSpeed.at(0.8));
    }

    public Path grab1start() {
        return Paths.curve(startPose, grab1startControl1, gp2_start)
                .linear(startPose, gp2_start)
                .with(Constants.foresightConfig.maxPathSpeed.at(0.75));
    }

    public Path gp2() {
        return Paths.line(gp2_start, gp2_end)
                .constant(gp2_start)
                .with(Constants.foresightConfig.maxPathSpeed.at(0.4));
    }

    public Path gp2_2() {
        return Paths.line(gp2_end, gp2_end2)
                .constant(gp2_end2)
                .with(Constants.foresightConfig.maxPathSpeed.at(0.5));
    }

    public Path shoot3curve() {
        return Paths.curve(gp2_end2, shoot3curveControl1, shoot3curve)
                .linear(gp2_end2, shoot3curve)
                .with(Constants.foresightConfig.maxPathSpeed.at(0.95));
    }

    public Path shoot3FromGp2Start() {
        return Paths.curve(gp2_start, shoot3FromGp2StartControl, shoot3curve)
                .linear(gp2_start, shoot3curve)
                .with(Constants.foresightConfig.maxPathSpeed.at(0.8));
    }

    public Path graboFlower() {
        return Paths.line(shoot3curve, graboFlower)
                .tangent()
                .with(Constants.foresightConfig.maxPathSpeed.at(0.7));
    }

    public Path graboFlower2() {
        return Paths.line(graboFlower, graboFlower2)
                .reverseTangent()
                .with(Constants.foresightConfig.maxPathSpeed.at(0.5));
    }

    public Path park() {
        return Paths.curve(graboFlower2, parkControl1, parkPose)
                .linear(graboFlower2, parkPose)
                .with(Constants.foresightConfig.maxPathSpeed.at(0.85));
    }

    private static double wrap180(double angleDeg) {
        while (angleDeg > 180.0) {
            angleDeg -= 360.0;
        }
        while (angleDeg < -180.0) {
            angleDeg += 360.0;
        }
        return angleDeg;
    }

    private static double angleDegToServoPosition(double angleDeg) {
        double rawPos = RobotConstants.SERVO_FORWARD_0_POS + (angleDeg * RobotConstants.POS_PER_DEGREE);
        return Math.max(RobotConstants.SERVO_LEFT_180_POS,
                Math.min(RobotConstants.SERVO_RIGHT_180_POS, rawPos));
    }

    private static double servoPosToAngleDeg(double servoPos) {
        return (servoPos - RobotConstants.SERVO_FORWARD_0_POS) / RobotConstants.POS_PER_DEGREE;
    }

    private static double selectClosestServoBranch(double angleDeg, double preferredServoPos) {
        double wrapped = wrap180(angleDeg);
        double primaryPos = angleDegToServoPosition(wrapped);
        double alternateAngle = (wrapped >= 0.0) ? (wrapped - 360.0) : (wrapped + 360.0);
        if (Math.abs(alternateAngle) <= 185.0) {
            double alternatePos = angleDegToServoPosition(alternateAngle);
            if (Math.abs(alternatePos - preferredServoPos) < Math.abs(primaryPos - preferredServoPos)) {
                return alternatePos;
            }
        }
        return primaryPos;
    }

    private static double calculateServoPositionForTarget(
            Pose robotPose, double targetX, double targetY, double preferredServoPos) {
        double robotHeadingDeg = Math.toDegrees(robotPose.heading());
        double fieldTargetAngleDeg = Math.toDegrees(Math.atan2(targetY - robotPose.y(), targetX - robotPose.x()));
        double deltaDeg = wrap180(robotHeadingDeg - fieldTargetAngleDeg);
        return selectClosestServoBranch(deltaDeg, preferredServoPos);
    }

    /**
     * Calculates the turret servo position from live field position (follower.pose())
     * combined with the Limelight horizontal distance when tags are visible.
     */
    private double calculateLiveOppositeHiveServoPos(double preferredServoPos) {
        Pose pose = follower.pose();
        double robotHeadingDeg = Math.toDegrees(pose.heading());
        double dxField = OPPOSITE_HIVE_X - pose.x();
        double dyField = OPPOSITE_HIVE_Y - pose.y();
        double fieldTargetAngleDeg = Math.toDegrees(Math.atan2(dyField, dxField));

        if (limelightFloorDistanceIn > 0.0) {
            double wallDistY = Math.abs(dyField);
            if (limelightFloorDistanceIn > wallDistY) {
                double lateralMag = Math.sqrt((limelightFloorDistanceIn * limelightFloorDistanceIn) - (wallDistY * wallDistY));
                double dxFromDistance = (dxField >= 0.0) ? lateralMag : -lateralMag;
                double distTargetAngleDeg = Math.toDegrees(Math.atan2(dyField, dxFromDistance));
                // Blend field-pose angle with Limelight-distance-derived angle
                double blendedFieldAngle = fieldTargetAngleDeg + 0.5 * wrap180(distTargetAngleDeg - fieldTargetAngleDeg);
                return selectClosestServoBranch(robotHeadingDeg - blendedFieldAngle, preferredServoPos);
            }
        }
        return selectClosestServoBranch(robotHeadingDeg - fieldTargetAngleDeg, preferredServoPos);
    }

    private static double estimateDiagonalDistanceFromTy(double tyDeg) {
        double elevationDeg = RobotConstants.MOUNT_ANGLE_DEG + tyDeg;
        if (elevationDeg <= 0.0 || elevationDeg >= 90.0) {
            return -1.0;
        }
        double sinVal = Math.sin(Math.toRadians(elevationDeg));
        return sinVal > 1e-3
                ? (RobotConstants.TARGET_HEIGHT_IN - RobotConstants.CAMERA_HEIGHT_IN) / sinVal
                : -1.0;
    }

    private static double estimateFloorDistance(double diagonalDistanceIn, double tyDeg) {
        if (diagonalDistanceIn <= 0.0 || !Double.isFinite(tyDeg)) {
            return -1.0;
        }
        double elevationRad = Math.toRadians(RobotConstants.MOUNT_ANGLE_DEG + tyDeg);
        return diagonalDistanceIn * Math.cos(elevationRad);
    }

    private void clearDetectedTags() {
        goalDetected = false;
        audienceTagsVisible = false;
        scoringTagsVisible = false;
        goalTagCount = 0;
        detectedGoalTagIds = "None";
        limelightDistanceIn = -1.0;
        limelightFloorDistanceIn = -1.0;
        lastAvgBlueTyDeg = Double.NaN;
    }

    private void observeBlueTags() {
        cameraFrameValid = false;
        if (limelight == null) {
            limelightConnected = false;
            cameraStatus = "NO LIMELIGHT";
            clearDetectedTags();
            return;
        }

        limelightConnected = limelight.isConnected();
        if (!limelightConnected) {
            cameraStatus = "DISCONNECTED";
            clearDetectedTags();
            return;
        }

        LLResult result = limelight.getLatestResult();
        long now = System.nanoTime();
        long maxAgeNanos = RobotConstants.MAX_FRAME_AGE_MS * 1_000_000L;
        if (result == null) {
            cameraStatus = "WAITING FOR FRAME";
            clearDetectedTags();
            return;
        }
        if (result.getPipelineIndex() != RobotConstants.APRILTAG_PIPELINE) {
            cameraStatus = "WRONG PIPELINE (" + result.getPipelineIndex() + ")";
            clearDetectedTags();
            return;
        }
        if (result.getStaleness() >= RobotConstants.MAX_FRAME_AGE_MS || !Double.isFinite(result.getTimestamp())) {
            cameraStatus = "STALE FRAME";
            clearDetectedTags();
            return;
        }

        cameraFrameValid = true;
        if (result.getTimestamp() == lastCameraTimestamp) {
            if (now - lastFrameNanos >= maxAgeNanos) {
                cameraStatus = "STALE FRAME";
                cameraFrameValid = false;
                clearDetectedTags();
            }
            return;
        }

        audienceTagsVisible = false;
        scoringTagsVisible = false;
        double sumBlueTy = 0.0;
        int blueTagCount = 0;
        StringBuilder tagIds = new StringBuilder();
        for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
            int id = tag.getFiducialId();
            boolean isBlueScoring = id >= 38 && id <= 41;
            boolean isBlueAudience = id >= 42 && id <= 45;
            scoringTagsVisible |= isBlueScoring;
            audienceTagsVisible |= isBlueAudience;
            if (isBlueScoring || isBlueAudience) {
                if (tagIds.length() > 0) {
                    tagIds.append(", ");
                }
                tagIds.append(id);
                if (Double.isFinite(tag.getTargetYDegrees())) {
                    sumBlueTy += tag.getTargetYDegrees();
                    blueTagCount++;
                }
            }
        }
        goalTagCount = blueTagCount;
        goalDetected = audienceTagsVisible || scoringTagsVisible;
        detectedGoalTagIds = (tagIds.length() > 0) ? tagIds.toString() : "None";
        cameraStatus = goalDetected ? "GOAL DETECTED" : "NO GOAL IN VIEW";
        if (blueTagCount > 0) {
            lastAvgBlueTyDeg = sumBlueTy / blueTagCount;
            limelightDistanceIn = estimateDiagonalDistanceFromTy(lastAvgBlueTyDeg);
            limelightFloorDistanceIn = estimateFloorDistance(limelightDistanceIn, lastAvgBlueTyDeg);
        } else {
            lastAvgBlueTyDeg = Double.NaN;
            limelightDistanceIn = -1.0;
            limelightFloorDistanceIn = -1.0;
        }
        lastCameraTimestamp = result.getTimestamp();
        lastFrameNanos = now;
    }

    private Command captureTagStateAtShoot2() {
        return Command.build()
                .setStart(() -> {
                    scoringTagFrameValidAtShoot2 = cameraFrameValid;
                    scoringTagsVisibleAtShoot2 = cameraFrameValid && scoringTagsVisible;
                })
                .setDone(() -> true);
    }

    private void applyLiveTurretPosition(double targetServoPos) {
        kpShooter.setTurretPosition(targetServoPos);
        if (aimController != null) {
            aimController.setTurretAngleDeg(servoPosToAngleDeg(targetServoPos));
        }
    }

    /**
     * Continuously tracks the opposite hive from follower.pose() (+ Limelight distance when visible)
     * while driving a path so the turret is already pre-aimed before the robot stops.
     */
    private Command trackOppositeHiveDuringDrive(Path path) {
        return trackOppositeHiveDuringDrive(path, null);
    }

    private Command trackOppositeHiveDuringDrive(Path path, Double forcedPreferredServoPos) {
        double[] preferredServoPos = new double[1];
        return Command.build()
                .setStart(() -> {
                    follower.follow(path);
                    double currentServoPos = kpShooter.turretSPos;
                    if (currentServoPos < RobotConstants.SERVO_LEFT_180_POS
                            || currentServoPos > RobotConstants.SERVO_RIGHT_180_POS) {
                        currentServoPos = RobotConstants.SERVO_FORWARD_0_POS;
                    }
                    preferredServoPos[0] = forcedPreferredServoPos != null
                            ? forcedPreferredServoPos
                            : currentServoPos;
                    double livePos = calculateLiveOppositeHiveServoPos(preferredServoPos[0]);
                    applyLiveTurretPosition(livePos);
                    turretAimStatus = "DRIVING PRE-AIM";
                })
                .setExecute(() -> {
                    if (forcedPreferredServoPos == null) {
                        preferredServoPos[0] = kpShooter.turretSPos;
                    }
                    double livePos = calculateLiveOppositeHiveServoPos(preferredServoPos[0]);
                    applyLiveTurretPosition(livePos);
                })
                .setDone(follower::atParametricEnd);
    }

    /**
     * Refines turret alignment at the shooting stop using live Limelight tracking (TurretAimController),
     * field-position + Limelight-distance calculation, and +/-180 deg seam unwrapping.
     */
    private Command aimTurretWithLimelight(double timeoutSeconds) {
        long timeoutNanos = (long) (timeoutSeconds * 1_000_000_000L);
        long[] startNanos = new long[1];
        long[] lastFlipNanos = new long[1];
        boolean[] aligned = new boolean[1];

        return Command.build()
                .setStart(() -> {
                    startNanos[0] = System.nanoTime();
                    lastFlipNanos[0] = 0L;
                    aligned[0] = false;
                    double livePreAim = calculateLiveOppositeHiveServoPos(kpShooter.turretSPos);
                    applyLiveTurretPosition(livePreAim);
                    turretAimStatus = "AIMING";
                })
                .setExecute(() -> {
                    long now = System.nanoTime();
                    if (aimController == null) {
                        aligned[0] = true;
                        return;
                    }
                    TurretAimController.AimStatus status = aimController.update();
                    kpShooter.turretSPos = status.servoPosition;
                    turretAimStatus = status.statusText;
                    lastAimTxDeg = status.hasTarget ? status.centerTxDeg : Double.NaN;
                    lastAimClusterName = status.hasTarget ? status.clusterName : "None";

                    if (status.hasTarget) {
                        if (status.distanceIn > 0.0) {
                            limelightDistanceIn = status.distanceIn;
                            if (Double.isFinite(status.centerTyDeg)) {
                                limelightFloorDistanceIn = estimateFloorDistance(status.distanceIn, status.centerTyDeg);
                            }
                        }

                        // If the servo is pinned at +/-180 deg stop while error pushes further past the stop,
                        // unwrap to the opposite +/-180 deg branch so it can continue tracking.
                        boolean canFlip = (now - lastFlipNanos[0]) > 600_000_000L;
                        if (canFlip && status.servoPosition <= RobotConstants.SERVO_LEFT_180_POS + SEAM_GUARD_MARGIN
                                && status.centerTxDeg < -RobotConstants.DEADBAND_DEG) {
                            double unwrappedDeg = servoPosToAngleDeg(status.servoPosition) + 360.0 + status.centerTxDeg;
                            applyLiveTurretPosition(angleDegToServoPosition(unwrappedDeg));
                            lastFlipNanos[0] = now;
                            turretAimStatus = "UNWRAP RIGHT";
                            aligned[0] = false;
                            return;
                        }
                        if (canFlip && status.servoPosition >= RobotConstants.SERVO_RIGHT_180_POS - SEAM_GUARD_MARGIN
                                && status.centerTxDeg > RobotConstants.DEADBAND_DEG) {
                            double unwrappedDeg = servoPosToAngleDeg(status.servoPosition) - 360.0 + status.centerTxDeg;
                            applyLiveTurretPosition(angleDegToServoPosition(unwrappedDeg));
                            lastFlipNanos[0] = now;
                            turretAimStatus = "UNWRAP LEFT";
                            aligned[0] = false;
                            return;
                        }

                        aligned[0] = status.aligned;
                    } else {
                        // No tag in view: hold the field-pose aim and preserve the current servo branch.
                        double baseAngleDeg = servoPosToAngleDeg(
                                calculateLiveOppositeHiveServoPos(kpShooter.turretSPos)
                        );
                        applyLiveTurretPosition(angleDegToServoPosition(baseAngleDeg));
                        aligned[0] = false;
                    }
                })
                .setDone(() -> aligned[0] || (System.nanoTime() - startNanos[0] >= timeoutNanos));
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

    private Command oppositeHiveAfterGp2() {
        return sequential(
                trackOppositeHiveDuringDrive(shoot3curve()),
                shootAtOppositeHive()
        );
    }

    private Command shootAtOppositeHive() {
        return sequential(
                aimTurretWithLimelight(1.4),
                kpShooterCommands.spinUp(SHOOT_MAIN_VELOCITY, SHOOT_TOP_VELOCITY, 0.6),
                kpShooterCommands.shoot(),
                kpShooterCommands.wait(1.0),
                parallel(trackOppositeHiveDuringDrive(graboFlower(), RobotConstants.SERVO_RIGHT_180_POS), kpShooterCommands.intakeOn()),
                kpShooterCommands.wait(0.8),
                trackOppositeHiveDuringDrive(graboFlower2()),
                aimTurretWithLimelight(1.4),
                kpShooterCommands.spinUp(SHOOT_MAIN_VELOCITY, SHOOT_TOP_VELOCITY, 0.6),
                kpShooterCommands.shoot(),
                kpShooterCommands.wait(1.0),
                parallel(
                        follow(follower, park()),
                        kpShooterCommands.setTurretPosition(RobotConstants.SERVO_FORWARD_0_POS)
                )
        );
    }

    private Command routeViaGp2StartToShoot3() {
        return sequential(
                kpShooterCommands.lowerFlower(),
                trackOppositeHiveDuringDrive(gp2_curve()),
                trackOppositeHiveDuringDrive(shoot3FromGp2Start()),
                shootAtOppositeHive()
        );
    }

    private Command shoot2AndChooseRoute() {
        return chooseRoute(
                () -> scoringTagFrameValidAtShoot2 && scoringTagsVisibleAtShoot2,
                sequential(
                        kpShooterCommands.shoot(),
                        kpShooterCommands.wait(1.0),
                        routeViaGp2StartToShoot3()
                ),
                routeViaGp2StartToShoot3()
        );
    }

    private Command autoRoutine() {
        Command gp1ThenShoot2 = sequential(
                parallel(follow(follower, gp1_curve()), kpShooterCommands.intakeOn()),
                follow(follower, gp1()),
                kpShooterCommands.wait(0.8),
                follow(follower, shoot2()),
                kpShooterCommands.wait(1.0),
                captureTagStateAtShoot2(),
                shoot2AndChooseRoute()
        );

        return sequential(
                parallel(kpShooterCommands.spinUp(SHOOT_MAIN_VELOCITY, SHOOT_TOP_VELOCITY)),
                kpShooterCommands.shoot(),
                kpShooterCommands.wait(1.0),
                gp1ThenShoot2
        );
    }

    private void updateCameraTelemetry() {
        Pose pose = follower.pose();
        telemetry.addData("Battery (V)", "%.2f", kpShooter.getLastBatteryVoltage());
        telemetry.addData("Main Flywheel (tgt/act/pwr)", "%.0f / %.0f / %.3f",
                kpShooter.getTargetMainVelocity(), kpShooter.getMainVelocity(), kpShooter.getLastMainPower());
        telemetry.addData("Back Flywheel (tgt/act/pwr)", "%.0f / %.0f / %.3f",
                kpShooter.getTargetTopVelocity(), kpShooter.getTopVelocity(), kpShooter.getLastTopPower());
        telemetry.addData("Camera status", cameraStatus);
        telemetry.addData("Limelight connected", limelightConnected);
        telemetry.addData("Camera frame valid", cameraFrameValid);
        telemetry.addData("Goal detected", goalDetected);
        telemetry.addData("Goal tag count", goalTagCount);
        telemetry.addData("Goal tag IDs", detectedGoalTagIds);
        telemetry.addData("Audience tags visible", audienceTagsVisible);
        telemetry.addData("Scoring tags visible", scoringTagsVisible);
        telemetry.addData("Blue scoring tags 38-41 visible at shoot2", scoringTagsVisibleAtShoot2);
        telemetry.addData("Shoot2 tag frame valid", scoringTagFrameValidAtShoot2);
        telemetry.addData("Limelight distance (in)", limelightDistanceIn > 0
                ? String.format("%.1f", limelightDistanceIn) : "Unavailable");
        telemetry.addData("Limelight floor dist (in)", limelightFloorDistanceIn > 0
                ? String.format("%.1f", limelightFloorDistanceIn) : "Unavailable");
        telemetry.addData("Turret aim status", turretAimStatus);
        telemetry.addData("Turret live pos", "%.3f (%.1f deg)",
                kpShooter.turretSPos, servoPosToAngleDeg(kpShooter.turretSPos));
        telemetry.addData("Turret aim cluster", lastAimClusterName);
        telemetry.addData("Turret TX (deg)", Double.isFinite(lastAimTxDeg)
                ? String.format("%.2f", lastAimTxDeg) : "N/A");
        telemetry.addData("Robot pose", "(%.1f, %.1f, %.1f deg)",
                pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.addData("Static Shoot3 / Flower2 pos", "%.3f / %.3f", shoot3TurretPos, graboFlower2TurretPos);
        telemetry.update();
    }

    @Override
    public void init() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);
        follower.update();

        kpShooter = new KpShooter(hardwareMap);
        kpShooterCommands = new KpShooterCommands(kpShooter);
        aimController = new TurretAimController(hardwareMap, TurretAimController.AllianceTarget.BLUE_HIVES);
        limelight = hardwareMap.get(Limelight3A.class, RobotConstants.LIMELIGHT_NAME);
        aimController.start();
    }

    @Override
    public void init_loop() {
        observeBlueTags();
        updateCameraTelemetry();
    }

    @Override
    public void start() {
        schedule(autoRoutine());
    }

    @Override
    public void loop() {
        follower.update();
        observeBlueTags();
        kpShooter.update();
        Scheduler.execute();
        updateCameraTelemetry();
    }

    @Override
    public void stop() {
        if (kpShooter != null) {
            kpShooter.stopAll();
        }
        if (aimController != null) {
            aimController.stop();
        }
    }
}
