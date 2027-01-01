package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.HashMap;
import java.util.Map;

public class TurretAimController {
    private static final long DISTANCE_TAG_STABILITY_NANOS = 150_000_000L;
    private final Map<Integer, Long> tagFirstSeenNanos = new HashMap<>();
    public enum AllianceTarget {
        RED_HIVES,   // IDs 30-33 & 34-37
        BLUE_HIVES   // IDs 38-41 & 42-45
    }

    public static class AimStatus {
        public final String statusText;
        public final boolean connected;
        public final boolean hasTarget;
        public final boolean aligned;
        public final String clusterName;
        public final int visibleTagCount;
        public final String visibleTagIds;
        public final double centerTxDeg;
        public final double centerTyDeg;
        public final double distanceIn;      // Straight-line diagonal distance (camera to cluster center)
        public final double turretAngleDeg;
        public final double servoPosition;

        AimStatus(String statusText, boolean connected, boolean hasTarget, boolean aligned,
                  String clusterName, int visibleTagCount, String visibleTagIds,
                  double centerTxDeg, double centerTyDeg,
                  double distanceIn, double turretAngleDeg, double servoPosition) {
            this.statusText = statusText;
            this.connected = connected;
            this.hasTarget = hasTarget;
            this.aligned = aligned;
            this.clusterName = clusterName;
            this.visibleTagCount = visibleTagCount;
            this.visibleTagIds = visibleTagIds;
            this.centerTxDeg = centerTxDeg;
            this.centerTyDeg = centerTyDeg;
            this.distanceIn = distanceIn;
            this.turretAngleDeg = turretAngleDeg;
            this.servoPosition = servoPosition;
        }
    }

    static class ClusterTarget {
        final String name;
        final int tagCount;
        final String tagIds;
        final double tx;
        final double ty;
        final double diagonalDistanceIn;

        ClusterTarget(String name, int tagCount, String tagIds, double tx, double ty, double diagonalDistanceIn) {
            this.name = name;
            this.tagCount = tagCount;
            this.tagIds = tagIds;
            this.tx = tx;
            this.ty = ty;
            this.diagonalDistanceIn = diagonalDistanceIn;
        }
    }

    private final Limelight3A limelight;
    private final Servo turretServo;
    private AllianceTarget allianceTarget;

    private double turretPos = RobotConstants.SERVO_FORWARD_0_POS;
    private double lastCameraTimestamp = Double.NaN;
    private long frameFirstSeenNanos = 0L;
    private long lastServoUpdateNanos = 0L;
    private static final long TURN_VISION_SETTLE_NANOS = 80_000_000L;
    private double lastChassisHeadingDeg = Double.NaN;
    private double lastPivotX = Double.NaN;
    private double lastPivotY = Double.NaN;
    private double hiveX = Double.NaN;
    private double hiveY = Double.NaN;
    private boolean hivePositionFromMap;
    private long lastChassisTurnNanos;
    private boolean headingLockAcquired;
    private double prevTx = Double.NaN;
    private String prevClusterName = "";

    private AimStatus latestStatus;

    public TurretAimController(HardwareMap hardwareMap, AllianceTarget allianceTarget) {
        this.limelight = hardwareMap.get(Limelight3A.class, RobotConstants.LIMELIGHT_NAME);
        this.turretServo = hardwareMap.get(Servo.class, RobotConstants.TURRET_SERVO_NAME);
        this.allianceTarget = allianceTarget;

        centerTurret();
        this.latestStatus = new AimStatus(
                "INITIALIZED", false, false, false, "", 0, "[]",
                0.0, 0.0, -1.0, 0.0, turretPos
        );
    }

    public void start() {
        limelight.setPollRateHz(RobotConstants.LIMELIGHT_POLL_RATE_HZ);
        limelight.pipelineSwitch(RobotConstants.APRILTAG_PIPELINE);
        limelight.start();
    }

    public void stop() {
        limelight.stop();
    }

    public void setAllianceTarget(AllianceTarget allianceTarget) {
        this.allianceTarget = allianceTarget;
        this.prevTx = Double.NaN;
        this.prevClusterName = "";
        clearMotionLock();
        tagFirstSeenNanos.clear();
    }

    public void centerTurret() {
        setTurretAngleDeg(0.0);
    }

    public void setTurretAngleDeg(double angleDeg) {
        clearMotionLock();
        applyTurretAngleDeg(angleDeg);
    }

    private void clearMotionLock() {
        headingLockAcquired = false;
        hiveX = Double.NaN;
        hiveY = Double.NaN;
        hivePositionFromMap = false;
    }

    private void applyTurretAngleDeg(double angleDeg) {
        double targetPos = RobotConstants.SERVO_FORWARD_0_POS + (angleDeg * RobotConstants.POS_PER_DEGREE);
        turretPos = clamp(targetPos, RobotConstants.SERVO_LEFT_180_POS, RobotConstants.SERVO_RIGHT_180_POS);
        turretServo.setPosition(turretPos);
    }

    // Identifies the camera frame consumed by the most recent update.
    double getLastCameraTimestamp() {
        return lastCameraTimestamp;
    }

    public AimStatus update() {
        return update(true);
    }

    /** Read vision even when the driver has manual control of the turret. */
    AimStatus update(boolean autoAim) {
        if (!autoAim) prevTx = Double.NaN;

        LLResult result = limelight.getLatestResult();
        boolean connected = limelight.isConnected();

        long nowNanos = System.nanoTime();
        boolean waitingForTurnFrame = compensateChassisMotion(pivotX, pivotY, chassisHeadingDeg, nowNanos);
        double cameraTimestamp = (result == null) ? Double.NaN : result.getTimestamp();
        boolean hasTimestamp = Double.isFinite(cameraTimestamp);
        boolean newFrame = hasTimestamp && (cameraTimestamp != lastCameraTimestamp);
        if (newFrame) {
            lastCameraTimestamp = cameraTimestamp;
            frameFirstSeenNanos = nowNanos;
        }

        double currentAngleDeg = (turretPos - RobotConstants.SERVO_FORWARD_0_POS) / RobotConstants.POS_PER_DEGREE;

        if (result == null) {
            latestStatus = new AimStatus("WAITING FOR LIMELIGHT", connected, false, false,
                    "", 0, "[]", 0.0, 0.0, -1.0, currentAngleDeg, turretPos);
            return latestStatus;
        }

        if (result.getPipelineIndex() != RobotConstants.APRILTAG_PIPELINE) {
            latestStatus = new AimStatus("WAITING FOR PIPELINE " + RobotConstants.APRILTAG_PIPELINE,
                    connected, false, false, "", 0, "[]", 0.0, 0.0, -1.0, currentAngleDeg, turretPos);
            return latestStatus;
        }

        if (!hasTimestamp
                || result.getStaleness() >= RobotConstants.MAX_FRAME_AGE_MS
                || (nowNanos - frameFirstSeenNanos) >= RobotConstants.MAX_FRAME_AGE_MS * 1_000_000L) {
            tagFirstSeenNanos.clear();
            latestStatus = new AimStatus("STALE FRAME", connected, false, false,
                    "", 0, "[]", 0.0, 0.0, -1.0, currentAngleDeg, turretPos);
            return latestStatus;
        }

        ClusterTarget target = findBestCluster(result, allianceTarget);
        if (target == null) {
            prevTx = Double.NaN;
            prevClusterName = "";
            String status = "NO HIVE CLUSTER IN VIEW";
            if (headingLockAcquired && Double.isFinite(chassisHeadingDeg)) {
                if (hivePositionFromMap) {
                    status = "AIMING AT MAPPED HIVE";
                } else {
                    status = Double.isFinite(hiveX) ? "TRACKING LAST HIVE POSITION" : "HOLDING LAST HIVE DIRECTION";
                }
            }
            latestStatus = new AimStatus(status, connected, false, false,
                    "", 0, "[]", 0.0, 0.0, -1.0, currentAngleDeg, turretPos);
            return latestStatus;
        }

        if (!Double.isFinite(target.tx) || !Double.isFinite(target.ty)) {
            latestStatus = new AimStatus("INVALID TARGET ANGLES", connected, false, false,
                    target.name, target.tagCount, target.tagIds, 0.0, 0.0, -1.0, currentAngleDeg, turretPos);
            return latestStatus;
        }

        boolean readyToUpdateServo = autoAim && newFrame && ((nowNanos - lastServoUpdateNanos) >= RobotConstants.SERVO_UPDATE_INTERVAL_MS * 1_000_000L);

        if (readyToUpdateServo) {
            if (Math.abs(target.tx) > RobotConstants.DEADBAND_DEG) {
                double derivative = (target.name.equals(prevClusterName) && Double.isFinite(prevTx))
                        ? (target.tx - prevTx)
                        : 0.0;
                double controlDeg = (RobotConstants.AIM_KP * target.tx) + (RobotConstants.AIM_KD * derivative);
                double delta = RobotConstants.TURN_SIGN * controlDeg * RobotConstants.POS_PER_DEGREE;
                double step = clamp(delta, -RobotConstants.MAX_STEP_PER_UPDATE, RobotConstants.MAX_STEP_PER_UPDATE);

                turretPos = clamp(turretPos + step,
                        RobotConstants.SERVO_LEFT_180_POS, RobotConstants.SERVO_RIGHT_180_POS);
                turretServo.setPosition(turretPos);
            }
            prevTx = target.tx;
            prevClusterName = target.name;
            lastServoUpdateNanos = nowNanos;
        }

        currentAngleDeg = (turretPos - RobotConstants.SERVO_FORWARD_0_POS) / RobotConstants.POS_PER_DEGREE;
        boolean aligned = !waitingForTurnFrame && Math.abs(target.tx) <= RobotConstants.AIM_TOLERANCE_DEG;
        String statusText = waitingForTurnFrame ? "COMPENSATING CHASSIS MOTION" : aligned ? "ALIGNED" : "TRACKING";

        latestStatus = new AimStatus(
                statusText, connected, true, aligned,
                target.name, target.tagCount, target.tagIds, target.tx, target.ty,
                target.diagonalDistanceIn, currentAngleDeg, turretPos
        );
        return latestStatus;
    }

    static ClusterTarget findBestCluster(LLResult result, AllianceTarget alliance) {
        int hive1Start = (alliance == AllianceTarget.RED_HIVES) ? 30 : 38;
        int hive2Start = (alliance == AllianceTarget.RED_HIVES) ? 34 : 42;
        String hive1Name = (alliance == AllianceTarget.RED_HIVES) ? "Red Hive 1 (30-33)" : "Blue Hive 1 (38-41)";
        String hive2Name = (alliance == AllianceTarget.RED_HIVES) ? "Red Hive 2 (34-37)" : "Blue Hive 2 (42-45)";

        List<LLResultTypes.FiducialResult> hive1Tags = new ArrayList<>();
        List<LLResultTypes.FiducialResult> hive2Tags = new ArrayList<>();
        double hive1Area = 0.0;
        double hive2Area = 0.0;

        for (LLResultTypes.FiducialResult fiducial : result.getFiducialResults()) {
            int id = fiducial.getFiducialId();
            if (id >= hive1Start && id <= hive1Start + 3) {
                hive1Tags.add(fiducial);
                hive1Area += fiducial.getTargetArea();
            } else if (id >= hive2Start && id <= hive2Start + 3) {
                hive2Tags.add(fiducial);
                hive2Area += fiducial.getTargetArea();
            }
        }

        if (hive1Tags.isEmpty() && hive2Tags.isEmpty()) {
            tagFirstSeenNanos.clear();
            return null;
        }

        if (hive1Area >= hive2Area) {
            return buildRowCenteredCluster(hive1Name, hive1Tags, hive1Start);
        } else {
            return buildRowCenteredCluster(hive2Name, hive2Tags, hive2Start);
        }
    }

    private ClusterTarget buildRowCenteredCluster(
            String name, List<LLResultTypes.FiducialResult> tags, int baseId) {
        double sumRawTx = 0.0;
        double sumRawTy = 0.0;
        double sumStableTy = 0.0;
        int stableTagCount = 0;
        double sumTagOffsetX = 0.0;
        List<Integer> tagIds = new ArrayList<>(tags.size());

        for (LLResultTypes.FiducialResult tag : tags) {
            sumRawTx += tag.getTargetXDegrees();
            double tagTy = tag.getTargetYDegrees();
            sumRawTy += tagTy;
            int tagId = tag.getFiducialId();
            Long firstSeen = tagFirstSeenNanos.get(tagId);
            if (firstSeen == null) {
                tagFirstSeenNanos.put(tagId, frameFirstSeenNanos);
            } else if (frameFirstSeenNanos - firstSeen >= DISTANCE_TAG_STABILITY_NANOS
                    && Double.isFinite(tagTy)) {
                sumStableTy += tagTy;
                stableTagCount++;
            }
            tagIds.add(tagId);
            sumTagOffsetX += getRowOffsetFromCenterInches(baseId, tagId - baseId);
        }
        int count = tags.size();
        double avgRawTx = sumRawTx / count;
        double avgRawTy = sumRawTy / count;
        double avgTagOffsetXIn = sumTagOffsetX / count;
        double diagonalDistIn = estimateDiagonalDistanceFromTy(avgRawTy);
        double centerTx = avgRawTx;
// Internal horizontal projection only used to convert horizontal tag spacing into yaw degrees
        double elevationRad = Math.toRadians(RobotConstants.MOUNT_ANGLE_DEG + avgRawTy);
        double floorDistIn = (diagonalDistIn > 0.0) ? diagonalDistIn * Math.cos(elevationRad) : -1.0;
        if (floorDistIn > 0.0) {
            double xCorrectionDeg = Math.toDegrees(Math.atan2(-avgTagOffsetXIn, floorDistIn));
            centerTx = avgRawTx + xCorrectionDeg;
        }
        tagFirstSeenNanos.keySet().retainAll(tagIds);
        Collections.sort(tagIds);
        double distanceTy = stableTagCount > 0 ? sumStableTy / stableTagCount : avgRawTy;
        double distanceIn = stableTagCount > 0 ? estimateDiagonalDistanceFromTy(distanceTy) : -1.0;
        return new ClusterTarget(name, count, tagIds.toString(), centerTx, distanceTy, distanceIn);
    }
    private static double getRowOffsetFromCenterInches(int baseId, int indexInRow) {
        if (baseId == 30) {
            // 3.25 in tags with edge gaps of 0.5, 2.2, and 0.5 in.
            double innerOffsetIn = (3.25 + 2.2) / 2.0;
            double outerOffsetIn = innerOffsetIn + 3.25 + 0.5;
            switch (indexInRow) {
                case 0: return -outerOffsetIn;
                case 1: return -innerOffsetIn;
                case 2: return innerOffsetIn;
                case 3: return outerOffsetIn;
                default: return 0.0;
            }
        }
        switch (indexInRow) {
            case 0: return -1.5 * RobotConstants.TAG_SPACING_IN;
            case 1: return -0.5 * RobotConstants.TAG_SPACING_IN;
            case 2: return +0.5 * RobotConstants.TAG_SPACING_IN;
            case 3: return +1.5 * RobotConstants.TAG_SPACING_IN;
            default: return 0.0;
        }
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
    private static double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }
}