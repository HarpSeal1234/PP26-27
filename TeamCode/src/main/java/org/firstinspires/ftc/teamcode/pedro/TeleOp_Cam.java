
package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;


@TeleOp(name = "Tele_cam", group = "Linear OpMode")
public class TeleOp_Cam extends LinearOpMode {

    public PIDFCoefficients flywheelPIDF =
            new PIDFCoefficients(1.8, 0.1, 0.5, 13.65);
    public PIDFCoefficients flywheel2PIDF =
            new PIDFCoefficients(7.25, 0.05, 0, 16.3);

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

    double turretSPos = 0.5;

    public double velocity = 0;
    public double velocity2 = 0;

    double flowerDownPos = 0.31;
    double flowerUpPos = 0.9;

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
    private static final double NO_TARGET_CENTER_TIMEOUT_SECONDS = 3.5;
    private TurretAimController aimController;
    private final ElapsedTime noTargetTimer = new ElapsedTime();

    // NEW: Alliance selection
    private TurretAimController.AllianceTarget allianceTarget =
            TurretAimController.AllianceTarget.RED_HIVES;

    private boolean previousAllianceButton = false;

    @Override
    public void runOpMode() {

        rf = hardwareMap.get(DcMotor.class, "rf");
        rb = hardwareMap.get(DcMotor.class, "rb");
        lf = hardwareMap.get(DcMotor.class, "lf");
        lb = hardwareMap.get(DcMotor.class, "lb");

        rf.setDirection(DcMotor.Direction.FORWARD);
        rb.setDirection(DcMotor.Direction.FORWARD);
        lf.setDirection(DcMotor.Direction.REVERSE);
        lb.setDirection(DcMotor.Direction.REVERSE);

        rf.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rb.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        lf.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        lb.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        intake1 = hardwareMap.get(DcMotorEx.class, "intake1");
        intake2 = hardwareMap.get(DcMotor.class, "intake2");

        intake1.setDirection(DcMotorEx.Direction.REVERSE);
        intake2.setDirection(DcMotor.Direction.REVERSE);
        intake1.setVelocity(intake1Vel);

        flower = hardwareMap.get(Servo.class, "flower");
        flower.setPosition(flowerUpPos);

        shooterMain = hardwareMap.get(DcMotorEx.class, "shooterMain");
        shooterMain.setDirection(DcMotorEx.Direction.REVERSE);
        shooterMain.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER, flywheelPIDF);
        shooterMain.setVelocity(0);

        shooterTop = hardwareMap.get(DcMotorEx.class, "shooterTop");
        shooterTop.setDirection(DcMotorSimple.Direction.FORWARD);
        shooterTop.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER, flywheel2PIDF);
        shooterTop.setVelocity(0);

        turretS = hardwareMap.get(Servo.class, "turretS");
        turretS.setPosition(turretSPos);

        // NEW: Initialize the aiming controller
        // Starts with RED alliance
        aimController = new TurretAimController(
                hardwareMap, allianceTarget
        );

        waitForStart();

        if (isStopRequested()) {
            return;
        }

        // NEW: Start Limelight
        aimController.start();
        noTargetTimer.reset();

        while (opModeIsActive()) {

            intake1Vel = intake1.getVelocity();

            // SHOOTER CONTROLS
            if (gamepad2.dpad_left) {
                velocity = 1000;
                velocity2 = 1250;
            } else if (gamepad2.dpad_right) {
                velocity = 0;
                velocity2 = 0;
            } else if (gamepad2.dpad_up) {
                velocity = velocity + 1;
            } else if (gamepad2.dpad_down) {
                velocity = velocity - 1;
            } else if (gamepad2.x) {
                velocity2 = velocity2 + 1;
            } else if (gamepad2.y) {
                velocity2 = velocity2 - 1;
            }

            shooterMain.setVelocity(velocity);
            shooterTop.setVelocity(velocity2);

            // INTAKE 1 CONTROLS
            if (gamepad1.right_bumper) {
                intake1Power = 0.8;
                intakeStatus = INTAKE_STATUS.INTAKE_STARTED;
                intakeOn = true;
            } else if (gamepad1.left_bumper) {
                intake1Power = 0;
                intakeStatus = INTAKE_STATUS.INTAKE_STOPPED;
                intakeOn = false;
            } else if (gamepad1.right_trigger > 0.12) {
                intake1Power = -1600;
            }

            intake1.setPower(intake1Power);

            // INTAKE 2 CONTROLS
            if (gamepad2.right_bumper) {
                intake2.setPower(0.8);
                intake1.setPower(0.8);
                intakeOn = true;
            } else if (gamepad2.left_bumper) {
                intake2.setPower(0);
            } else if (gamepad2.right_trigger > 0.12) {
                intake2.setPower(-0.8);
            }

            // FLOWER CONTROLS
            if (gamepad2.a) {
                flower.setPosition(flowerUpPos);
            } else if (gamepad2.b) {
                flower.setPosition(flowerDownPos);
            }

            // INTAKE JAM MONITORING
            if (intakeStatus == INTAKE_STATUS.INTAKE_STARTED
                    && intake1Vel > 800) {

                intakeStatus = INTAKE_STATUS.INTAKE_NEED_TO_BE_MONITORED;

            } else if (intakeStatus == INTAKE_STATUS.INTAKE_NEED_TO_BE_MONITORED
                    && intake1Vel < 200) {

                intakeStatus = INTAKE_STATUS.INTAKE_MONITORING;
                intakeTimer.reset();

            } else if (intakeStatus == INTAKE_STATUS.INTAKE_MONITORING
                    && intake1Vel < 400
                    && intakeTimer.milliseconds() > 50) {

                intakeStatus = INTAKE_STATUS.INTAKE_JAMMED;

            } else if (intakeStatus == INTAKE_STATUS.INTAKE_JAMMED) {

                intake1Power = 0;
                intakeOn = false;
                intakeTimer.reset();
                intakeStatus = INTAKE_STATUS.INTAKE_STOPPED;
            }

            // NEW: ALLIANCE TOGGLE
            // Press A + Y simultaneously on gamepad1
            boolean allianceButton =
                    gamepad1.a && gamepad1.y;

            if (allianceButton && !previousAllianceButton) {

                if (allianceTarget ==
                        TurretAimController.AllianceTarget.RED_HIVES) {

                    allianceTarget =
                            TurretAimController.AllianceTarget.BLUE_HIVES;

                } else {

                    allianceTarget =
                            TurretAimController.AllianceTarget.RED_HIVES;
                }

                aimController.setAllianceTarget(allianceTarget);
            }

            previousAllianceButton = allianceButton;

            // MANUAL TURRET ADJUSTMENT
            // The controller's internal position is updated too.
            if (gamepad1.dpad_up) {
                turretSPos += 0.001;
            } else if (gamepad1.dpad_down) {
                turretSPos -= 0.001;
            } else if (gamepad1.dpad_right) {
                turretSPos = 0.5;
            }

            turretSPos = Range.clip(turretSPos,
                    RobotConstants.SERVO_LEFT_180_POS,
                    RobotConstants.SERVO_RIGHT_180_POS);

            boolean manualTurretInput = gamepad1.dpad_up
                    || gamepad1.dpad_down
                    || gamepad1.dpad_right;
            if (manualTurretInput) {

                double manualAngle =
                        (turretSPos - RobotConstants.SERVO_FORWARD_0_POS)
                                / RobotConstants.POS_PER_DEGREE;

                aimController.setTurretAngleDeg(manualAngle);
                noTargetTimer.reset();
            }

            // NEW: AUTOMATIC GOAL AIMING
            TurretAimController.AimStatus aimStatus =
                    aimController.update();
            if (aimStatus.hasTarget) {
                noTargetTimer.reset();
                turretSPos = aimStatus.servoPosition;
            } else if (noTargetTimer.seconds() >= NO_TARGET_CENTER_TIMEOUT_SECONDS) {
                aimController.centerTurret();
                turretSPos = RobotConstants.SERVO_FORWARD_0_POS;
            }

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

            telemetry.addData("Alliance",
                    allianceTarget == TurretAimController.AllianceTarget.RED_HIVES
                            ? "RED" : "BLUE");

            telemetry.addData("Aim Status", aimStatus.statusText);
            telemetry.addData("Limelight Connected", aimStatus.connected);
            telemetry.addData("Has Target", aimStatus.hasTarget);
            telemetry.addData("Aligned", aimStatus.aligned);
            telemetry.addData("Hive Cluster", aimStatus.clusterName);
            telemetry.addData("Visible Tags", aimStatus.visibleTagCount);
            telemetry.addData("Target TX", aimStatus.centerTxDeg);
            telemetry.addData("Target TY", aimStatus.centerTyDeg);
            telemetry.addData("Distance (in)", aimStatus.distanceIn);
            telemetry.addData("Turret Angle", aimStatus.turretAngleDeg);
            telemetry.addData("Turret Servo", aimStatus.servoPosition);

            telemetry.update();
        }

        // NEW: Stop Limelight when TeleOp ends
        aimController.stop();
    }
}
