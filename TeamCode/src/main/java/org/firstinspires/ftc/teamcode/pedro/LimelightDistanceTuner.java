package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.pedro.TurretAimController.AllianceTarget;
import org.firstinspires.ftc.teamcode.pedro.TurretAimController.ClusterTarget;

@TeleOp(name = "Limelight Distance Tuner", group = "Tuning")
public class LimelightDistanceTuner extends LinearOpMode {
    private static final int FRAMES = 30;
    private static final double HEIGHT = RobotConstants.TARGET_HEIGHT_IN - RobotConstants.CAMERA_HEIGHT_IN;

    @Override
    public void runOpMode() {
        Limelight3A camera = hardwareMap.get(Limelight3A.class, RobotConstants.LIMELIGHT_NAME);
        camera.setPollRateHz(RobotConstants.LIMELIGHT_POLL_RATE_HZ);
        camera.pipelineSwitch(RobotConstants.APRILTAG_PIPELINE);
        AllianceTarget alliance = AllianceTarget.RED_HIVES;
        int tenths = 670;
        int count = 0;
        boolean capturing = false;
        double sumTy = 0;
        String cluster = "";
        double lastFrame = Double.NaN;
        long frameTime = 0;
        java.util.Map<Integer, Long> tagTimes = new java.util.HashMap<>();
        Gamepad now = new Gamepad();
        Gamepad prev = new Gamepad();

        telemetry.addLine("Camera only. Point at the cluster center and measure lens-to-center distance.");
        telemetry.update();
        waitForStart();
        if (isStopRequested()) return;
        now.copy(gamepad1);
        try {
            camera.start();
            while (opModeIsActive()) {
                prev.copy(now);
                now.copy(gamepad1);
                int delta = (now.dpad_up && !prev.dpad_up ? 10 : 0)
                        - (now.dpad_down && !prev.dpad_down ? 10 : 0)
                        + (now.dpad_right && !prev.dpad_right ? 1 : 0)
                        - (now.dpad_left && !prev.dpad_left ? 1 : 0);
                boolean switchSide = now.x && !prev.x;
                if (switchSide) {
                    alliance = alliance == AllianceTarget.RED_HIVES
                            ? AllianceTarget.BLUE_HIVES : AllianceTarget.RED_HIVES;
                }
                if (delta != 0 || switchSide || (now.b && !prev.b)) {
                    tenths = Range.clip(tenths + delta, (int) (HEIGHT * 10) + 1, 2000);
                    count = 0;
                    capturing = false;
                }
                double measured = tenths / 10.0;
                LLResult result = camera.getLatestResult();
                double stamp = result == null ? Double.NaN : result.getTimestamp();
                boolean fresh = Double.isFinite(stamp) && stamp != lastFrame;
                if (fresh) {
                    lastFrame = stamp;
                    frameTime = System.nanoTime();
                }
                ClusterTarget target = null;
                String status;
                if (!camera.isConnected()) {
                    status = "Disconnected";
                } else if (result == null || result.getPipelineIndex() != RobotConstants.APRILTAG_PIPELINE) {
                    status = "Waiting for AprilTag pipeline";
                } else if (!Double.isFinite(stamp) || result.getStaleness() >= RobotConstants.MAX_FRAME_AGE_MS
                        || System.nanoTime() - frameTime >= RobotConstants.MAX_FRAME_AGE_MS * 1_000_000L) {
                    status = "Stale frame";
                } else {
                    target = TurretAimController.findBestCluster(result, alliance, tagTimes, frameTime);
                    status = target == null ? "No matching cluster" : target.name;
                }

                if (target == null) tagTimes.clear();
                boolean centered = target != null && Double.isFinite(target.ty)
                        && Math.abs(target.tx) <= RobotConstants.AIM_TOLERANCE_DEG;
                if (now.a && !prev.a && centered) {
                    cluster = target.name;
                    count = 0;
                    sumTy = 0;
                    capturing = true;
                }
                if (capturing) {
                    if (!centered || !cluster.equals(target.name)) {
                        capturing = false;
                        count = 0;
                    } else if (fresh) {
                        sumTy += target.ty;
                        if (++count == FRAMES) capturing = false;
                    }
                }

                telemetry.addData("Target", "%s | %s", alliance, status);
                telemetry.addData("Measured diagonal", "%.1f in", measured);
                telemetry.addData("Mount", "%.2f deg | lens %.2f in | center %.2f in",
                        RobotConstants.MOUNT_ANGLE_DEG, RobotConstants.CAMERA_HEIGHT_IN,
                        RobotConstants.TARGET_HEIGHT_IN);
                if (target != null) {
                    telemetry.addData("TX / TY", "%.2f / %.2f deg | %d tags", target.tx, target.ty, target.tagCount);
                    if (target.diagonalDistanceIn > 0 && Double.isFinite(target.diagonalDistanceIn)) {
                        double corrected = TurretAimController.calibratedDistanceIn(target.diagonalDistanceIn);
                        telemetry.addData("Corrected distance", "%.2f in | error %+.2f in",
                                corrected, corrected - measured);
                        telemetry.addData("Raw distance", "%.2f in | error %+.2f in",
                                target.diagonalDistanceIn, target.diagonalDistanceIn - measured);
                    }
                }
                if (count == FRAMES) {
                    double pitch = Math.toDegrees(Math.asin(HEIGHT / measured)) - sumTy / FRAMES;
                    telemetry.addData("Last sample", "%s | %d frames", cluster, count);
                    telemetry.addData("Suggested mount", "%.2f deg (preview only)", pitch);
                } else if (capturing) {
                    telemetry.addData("Hold still", "%d / %d", count, FRAMES);
                } else {
                    telemetry.addLine(centered ? "Ready: tap A to sample" : "Point camera at cluster center");
                }
                telemetry.addLine("GP1 D-pad up/down +/-1 in, right/left +/-0.1 in");
                telemetry.addLine("X red/blue | A capture | B clear");
                telemetry.update();
                sleep(10);
            }
        } finally {
            camera.stop();
        }
    }
}
