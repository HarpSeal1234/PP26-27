/*

package org.firstinspires.ftc.teamcode.pedro;

import static org.firstinspires.ftc.teamcode.pedro.RobotConstants.AUDIENCE_SHOT_LINE_END_X;
import static org.firstinspires.ftc.teamcode.pedro.RobotConstants.AUDIENCE_SHOT_LINE_START_X;
import static org.firstinspires.ftc.teamcode.pedro.RobotConstants.AUDIENCE_SHOT_LINE_Y;
import static org.firstinspires.ftc.teamcode.pedro.RobotConstants.BLUE_HIVE_X;
import static org.firstinspires.ftc.teamcode.pedro.RobotConstants.HIVE_Y;
import static org.firstinspires.ftc.teamcode.pedro.RobotConstants.RED_HIVE_X;
import static org.firstinspires.ftc.teamcode.pedro.RobotConstants.SCORING_SHOT_LINE_END_X;
import static org.firstinspires.ftc.teamcode.pedro.RobotConstants.SCORING_SHOT_LINE_START_X;
import static org.firstinspires.ftc.teamcode.pedro.RobotConstants.SCORING_SHOT_LINE_Y;
import static org.firstinspires.ftc.teamcode.pedro.RobotConstants.SHOOTING_ZONE_HALF_WIDTH_IN;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;


public abstract class BiobuzzTele extends LinearOpMode {
    private enum ShootingZone { OUTSIDE, AUDIENCE, SCORING }

    public PIDFCoefficients flywheelPIDF = new PIDFCoefficients(
            RobotConstants.TELEOP_MAIN_SHOOTER_P, RobotConstants.TELEOP_MAIN_SHOOTER_I,
            RobotConstants.TELEOP_MAIN_SHOOTER_D, RobotConstants.TELEOP_MAIN_SHOOTER_F);
    public PIDFCoefficients flywheel2PIDF = new PIDFCoefficients(
            RobotConstants.TELEOP_TOP_SHOOTER_P, RobotConstants.TELEOP_TOP_SHOOTER_I,
            RobotConstants.TELEOP_TOP_SHOOTER_D, RobotConstants.TELEOP_TOP_SHOOTER_F);

    public DcMotor rf = null;
    public DcMotor rb = null;
    public DcMotor lf = null;
    public DcMotor lb = null;

    public DcMotorEx intake1 = null;
    public DcMotor intake2 = null;

    public Servo flower = null;
    public DcMotorEx shooterMain = null;
    public DcMotorEx shooterTop = null;
    public Servo turretS = null;

    double turretSPos = RobotConstants.SERVO_FORWARD_0_POS;

    public double velocity = 0;
    public double velocity2 = 0;

    protected enum INTAKE_STATUS {
        INTAKE_STOPPED,
        INTAKE_STARTED,
        INTAKE_NEED_TO_BE_MONITORED,
        INTAKE_MONITORING,
        INTAKE_JAMMED
    }

    protected double intake1Vel = 0.0;
    double intake1Power = 0;

    protected ElapsedTime intakeTimer = new ElapsedTime();
    protected INTAKE_STATUS intakeStatus = INTAKE_STATUS.INTAKE_STOPPED;

    public boolean intakeOn = false;

    // NEW: Automatic turret aiming
    private TurretAimController aimController;

    private final TurretAimController.AllianceTarget allianceTarget;

    protected BiobuzzTele(TurretAimController.AllianceTarget allianceTarget) {
        this.allianceTarget = allianceTarget;
    }

    @Override
    public void runOpMode() {

        rf = hardwareMap.get(DcMotor.class, RobotConstants.FRONT_RIGHT_MOTOR_NAME);
        rb = hardwareMap.get(DcMotor.class, RobotConstants.BACK_RIGHT_MOTOR_NAME);
        lf = hardwareMap.get(DcMotor.class, RobotConstants.FRONT_LEFT_MOTOR_NAME);
        lb = hardwareMap.get(DcMotor.class, RobotConstants.BACK_LEFT_MOTOR_NAME);

        rf.setDirection(RobotConstants.RIGHT_DRIVE_DIRECTION);
        rb.setDirection(RobotConstants.RIGHT_DRIVE_DIRECTION);
        lf.setDirection(RobotConstants.LEFT_DRIVE_DIRECTION);
        lb.setDirection(RobotConstants.LEFT_DRIVE_DIRECTION);

        rf.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rb.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        lf.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        lb.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        intake1 = hardwareMap.get(DcMotorEx.class, RobotConstants.INTAKE1_MOTOR_NAME);
        intake2 = hardwareMap.get(DcMotor.class, RobotConstants.INTAKE2_MOTOR_NAME);

        intake1.setDirection(RobotConstants.INTAKE1_DIRECTION);
        intake2.setDirection(RobotConstants.INTAKE2_DIRECTION);
        intake1.setVelocity(intake1Vel);

        flower = hardwareMap.get(Servo.class, RobotConstants.FLOWER_SERVO_NAME);
        flower.setPosition(RobotConstants.TELEOP_FLOWER_UP_POSITION);

        shooterMain = hardwareMap.get(DcMotorEx.class, RobotConstants.SHOOTER_MAIN_MOTOR_NAME);
        shooterMain.setDirection(RobotConstants.SHOOTER_MAIN_DIRECTION);
        shooterMain.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER, flywheelPIDF);
        shooterMain.setVelocity(0);

        shooterTop = hardwareMap.get(DcMotorEx.class, RobotConstants.SHOOTER_TOP_MOTOR_NAME);
        shooterTop.setDirection(RobotConstants.SHOOTER_TOP_DIRECTION);
        shooterTop.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER, flywheel2PIDF);
        shooterTop.setVelocity(0);

        turretS = hardwareMap.get(Servo.class, RobotConstants.TURRET_SERVO_NAME);
        turretS.setPosition(turretSPos);

        boolean redAlliance = allianceTarget == TurretAimController.AllianceTarget.RED_HIVES;
        String allianceLabel = redAlliance ? "RED" : "BLUE";
        double hiveX = redAlliance ? RED_HIVE_X : BLUE_HIVE_X;
        aimController = new TurretAimController(hardwareMap, allianceTarget);

        GoBildaPinpointDriver pinpoint = hardwareMap.tryGet(
                GoBildaPinpointDriver.class, RobotConstants.PINPOINT_NAME);
        Limelight3A limelight = hardwareMap.get(Limelight3A.class, RobotConstants.LIMELIGHT_NAME);
        telemetry.addData("Alliance", allianceLabel);
        telemetry.update();
        waitForStart();

        if (isStopRequested()) {
            return;
        }

        // NEW: Start Limelight
        aimController.start();
        ShootingZone lastShootingZone = ShootingZone.OUTSIDE;

        while (opModeIsActive()) {

            intake1Vel = intake1.getVelocity();

            // SHOOTER CONTROLS
            if (gamepad2.dpad_left) {
                velocity = RobotConstants.TELEOP_MAIN_SHOOTER_PRESET;
                velocity2 = RobotConstants.TELEOP_TOP_SHOOTER_PRESET;
            } else if (gamepad2.dpad_right) {
                velocity = 0;
                velocity2 = 0;
            } else if (gamepad2.dpad_up) {
                velocity += RobotConstants.TELEOP_SHOOTER_VELOCITY_STEP;
            } else if (gamepad2.dpad_down) {
                velocity -= RobotConstants.TELEOP_SHOOTER_VELOCITY_STEP;
            } else if (gamepad2.x) {
                velocity2 += RobotConstants.TELEOP_SHOOTER_VELOCITY_STEP;
            } else if (gamepad2.y) {
                velocity2 -= RobotConstants.TELEOP_SHOOTER_VELOCITY_STEP;
            }

            shooterMain.setVelocity(velocity);
            shooterTop.setVelocity(velocity2);

            // INTAKE 1 CONTROLS
            if (gamepad1.right_bumper) {
                intake1Power = RobotConstants.TELEOP_INTAKE_FORWARD_POWER;
                intakeStatus = INTAKE_STATUS.INTAKE_STARTED;
                intakeOn = true;
            } else if (gamepad1.left_bumper) {
                intake1Power = 0;
                intakeStatus = INTAKE_STATUS.INTAKE_STOPPED;
                intakeOn = false;
            } else if (gamepad1.right_trigger > RobotConstants.TELEOP_INTAKE_REVERSE_TRIGGER_THRESHOLD) {
                intake1Power = RobotConstants.TELEOP_INTAKE1_REVERSE_POWER;
            }

            intake1.setPower(intake1Power);

            // INTAKE 2 CONTROLS
            if (gamepad2.right_bumper) {
                intake2.setPower(RobotConstants.TELEOP_INTAKE_FORWARD_POWER);
                intake1.setPower(RobotConstants.TELEOP_INTAKE_FORWARD_POWER);
                intakeOn = true;
            } else if (gamepad2.left_bumper) {
                intake2.setPower(0);
            } else if (gamepad2.right_trigger > RobotConstants.TELEOP_INTAKE_REVERSE_TRIGGER_THRESHOLD) {
                intake2.setPower(-RobotConstants.TELEOP_INTAKE_FORWARD_POWER);
            }

            // FLOWER CONTROLS
            if (gamepad2.a) {
                flower.setPosition(RobotConstants.TELEOP_FLOWER_UP_POSITION);
            } else if (gamepad2.b) {
                flower.setPosition(RobotConstants.TELEOP_FLOWER_DOWN_POSITION);
            }

            // INTAKE JAM MONITORING
            if (intakeStatus == INTAKE_STATUS.INTAKE_STARTED
                    && intake1Vel > RobotConstants.TELEOP_INTAKE_SPINUP_VELOCITY) {

                intakeStatus = INTAKE_STATUS.INTAKE_NEED_TO_BE_MONITORED;

            } else if (intakeStatus == INTAKE_STATUS.INTAKE_NEED_TO_BE_MONITORED
                    && intake1Vel < RobotConstants.TELEOP_INTAKE_JAM_START_VELOCITY) {

                intakeStatus = INTAKE_STATUS.INTAKE_MONITORING;
                intakeTimer.reset();

            } else if (intakeStatus == INTAKE_STATUS.INTAKE_MONITORING
                    && intake1Vel < RobotConstants.TELEOP_INTAKE_JAM_RECOVERY_VELOCITY
                    && intakeTimer.milliseconds() > RobotConstants.TELEOP_INTAKE_JAM_CONFIRM_MS) {

                intakeStatus = INTAKE_STATUS.INTAKE_JAMMED;

            } else if (intakeStatus == INTAKE_STATUS.INTAKE_JAMMED) {

                intake1Power = 0;
                intakeOn = false;
                intakeTimer.reset();
                intakeStatus = INTAKE_STATUS.INTAKE_STOPPED;
            }

            // MANUAL TURRET ADJUSTMENT
            // The controller's internal position is updated too.
            if (gamepad1.dpad_up) {
                turretSPos += RobotConstants.TELEOP_TURRET_POSITION_STEP;
            } else if (gamepad1.dpad_down) {
                turretSPos -= RobotConstants.TELEOP_TURRET_POSITION_STEP;
            } else if (gamepad1.dpad_right) {
                turretSPos = RobotConstants.SERVO_FORWARD_0_POS;
            }

            turretSPos = Range.clip(turretSPos,
                    RobotConstants.SERVO_LEFT_180_POS,
                    RobotConstants.SERVO_RIGHT_180_POS);

            boolean manualTurret = gamepad1.dpad_up || gamepad1.dpad_down || gamepad1.dpad_right;
            if (manualTurret) {

                double manualAngle =
                        (turretSPos - RobotConstants.SERVO_FORWARD_0_POS)
                                / RobotConstants.POS_PER_DEGREE;

                aimController.setTurretAngleDeg(manualAngle);
            }

            // NEW: AUTOMATIC GOAL AIMING
            TurretAimController.AimStatus aimStatus;
            if (pinpoint != null) {
                pinpoint.update();
                double x = pinpoint.getPosX(DistanceUnit.INCH);
                double y = pinpoint.getPosY(DistanceUnit.INCH);
                double headingDeg = pinpoint.getHeading(UnnormalizedAngleUnit.DEGREES);
                ShootingZone zone = getShootingZone(x, y);
                if (!manualTurret && zone != ShootingZone.OUTSIDE && zone != lastShootingZone
                        && Double.isFinite(headingDeg)) {
                    aimController.acquireMappedHive(x, y, headingDeg, hiveX, HIVE_Y);
                }
                lastShootingZone = manualTurret || !Double.isFinite(headingDeg) ? ShootingZone.OUTSIDE : zone;
                aimStatus = aimController.update(x, y, headingDeg);
                telemetry.addData("Shooting zone", zone);
                telemetry.addData("Pinpoint pose (in, deg)", "%.1f, %.1f, %.0f", x, y, headingDeg);
                if (Double.isFinite(x) && Double.isFinite(y)) {
                    telemetry.addData("Distance to Audience shot line (in)", "%.1f",
                            distanceToShotLine(x, y, AUDIENCE_SHOT_LINE_START_X,
                                    AUDIENCE_SHOT_LINE_END_X, AUDIENCE_SHOT_LINE_Y));
                    telemetry.addData("Distance to Scoring shot line (in)", "%.1f",
                            distanceToShotLine(x, y, SCORING_SHOT_LINE_START_X,
                                    SCORING_SHOT_LINE_END_X, SCORING_SHOT_LINE_Y));
                }
            } else {
                aimStatus = aimController.update();
                telemetry.addData("Pinpoint pose", "Unavailable");
            }
            turretSPos = aimStatus.servoPosition;

            // DRIVE CONTROLS (UNCHANGED)
            double y = -gamepad1.left_stick_y;
            double x = gamepad1.left_stick_x;
            double rx = gamepad1.right_stick_x;

            double rfP = y - x - rx;
            double rbP = y + x - rx;
            double lfP = y + x + rx;
            double lbP = y - x + rx;

            rf.setPower(Range.clip(rfP, -1, 1));
            rb.setPower(Range.clip(rbP, -1, 1));
            lf.setPower(Range.clip(lfP, -1, 1));
            lb.setPower(Range.clip(lbP, -1, 1));

            // TELEMETRY
            telemetry.addData("velocity", velocity);
            telemetry.addData("velocity2", velocity2);
            telemetry.addData("intake1", intake1.getVelocity());
            telemetry.addData("intake on?", intakeOn);
            telemetry.addData("intake status", intakeStatus);

            telemetry.addData("Alliance", allianceLabel);

            telemetry.addData("Audience shot line", "(%.0f, %.0f) to (%.0f, %.0f)",
                    AUDIENCE_SHOT_LINE_START_X, AUDIENCE_SHOT_LINE_Y,
                    AUDIENCE_SHOT_LINE_END_X, AUDIENCE_SHOT_LINE_Y);
            telemetry.addData("Scoring shot line", "(%.0f, %.0f) to (%.0f, %.0f)",
                    SCORING_SHOT_LINE_START_X, SCORING_SHOT_LINE_Y,
                    SCORING_SHOT_LINE_END_X, SCORING_SHOT_LINE_Y);
            telemetry.addData("Aim Status", aimStatus.statusText);
            telemetry.addData("Limelight Connected", aimStatus.connected);
            telemetry.addData("Has Target", aimStatus.hasTarget);
            telemetry.addData("Aligned", aimStatus.aligned);
            telemetry.addData("Hive Cluster", aimStatus.clusterName);
            telemetry.addData("Visible Tags", aimStatus.visibleTagCount);
            telemetry.addData("Visible Tag IDs", aimStatus.visibleTagIds);
            telemetry.addData("Target TX", aimStatus.centerTxDeg);
            telemetry.addData("Target TY", aimStatus.centerTyDeg);
            telemetry.addData("Distance (in)", aimStatus.distanceIn);
            telemetry.addData("Turret Angle", aimStatus.turretAngleDeg);
            telemetry.addData("Turret Servo", aimStatus.servoPosition);
            if (gamepad1.left_stick_button) {
                reportTagCameraPose(limelight);
            }

            telemetry.update();
        }

        // NEW: Stop Limelight when TeleOp ends
        aimController.stop();
    }

    private static ShootingZone getShootingZone(double x, double y) {
        if (x >= AUDIENCE_SHOT_LINE_START_X && x <= AUDIENCE_SHOT_LINE_END_X
                && Math.abs(y - AUDIENCE_SHOT_LINE_Y) <= SHOOTING_ZONE_HALF_WIDTH_IN) {
            return ShootingZone.AUDIENCE;
        }
        if (x >= SCORING_SHOT_LINE_START_X && x <= SCORING_SHOT_LINE_END_X
                && Math.abs(y - SCORING_SHOT_LINE_Y) <= SHOOTING_ZONE_HALF_WIDTH_IN) {
            return ShootingZone.SCORING;
        }
        return ShootingZone.OUTSIDE;
    }

    private static double distanceToShotLine(double x, double y, double startX, double endX, double lineY) {
        return Math.hypot(x - Range.clip(x, startX, endX), y - lineY);
    }

    private void reportTagCameraPose(Limelight3A limelight) {
        LLResult frame = limelight.getLatestResult();
        if (!limelight.isConnected() || frame == null || !frame.isValid()
                || frame.getPipelineIndex() != RobotConstants.APRILTAG_PIPELINE
                || frame.getStaleness() >= RobotConstants.MAX_FRAME_AGE_MS) {
            telemetry.addData("Tag 3D pose", "No fresh AprilTag frame");
            return;
        }

        LLResultTypes.FiducialResult strongest = null;
        Pose3D strongestPose = null;
        for (LLResultTypes.FiducialResult tag : frame.getFiducialResults()) {
            Pose3D pose = tag.getTargetPoseCameraSpace();
            if (pose == null) {
                continue;
            }
            Position position = pose.getPosition();
            double distance = Math.hypot(Math.hypot(position.x, position.y), position.z);
            if (Double.isFinite(distance) && distance > 0
                    && (strongest == null || tag.getTargetArea() > strongest.getTargetArea())) {
                strongest = tag;
                strongestPose = pose;
            }
        }
        if (strongest == null) {
            telemetry.addData("Tag 3D pose", "Unavailable; check AprilTag 3D settings");
            return;
        }

        Position position = strongestPose.getPosition().toUnit(DistanceUnit.INCH);
        YawPitchRollAngles orientation = strongestPose.getOrientation();
        telemetry.addData("3D tag ID / frame age", "%d / %d ms", strongest.getFiducialId(), frame.getStaleness());
        telemetry.addData("Tag XYZ in camera frame (in)", "%.1f, %.1f, %.1f", position.x, position.y, position.z);
        telemetry.addData("Tag yaw, pitch, roll (deg)", "%.1f, %.1f, %.1f",
                orientation.getYaw(AngleUnit.DEGREES), orientation.getPitch(AngleUnit.DEGREES),
                orientation.getRoll(AngleUnit.DEGREES));
    }
}*/
