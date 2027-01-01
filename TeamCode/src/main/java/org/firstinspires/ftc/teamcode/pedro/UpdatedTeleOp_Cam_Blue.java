
package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

@TeleOp(name = "Updated TeleOp Cam Blue", group = "Linear OpMode")
public class UpdatedTeleOp_Cam_Blue extends LinearOpMode {

    public DcMotor rf = null;
    public DcMotor rb = null;
    public DcMotor lf = null;
    public DcMotor lb = null;

    public DcMotorEx intake1 = null;
    public DcMotor intake2 = null;

    public Servo flower = null;
    public Servo turretS = null;
    private double intakepower = 0.9;

    // ==========================================
    // SERVO POSITIONS
    // ==========================================

    double turretSPos = 0.5;

    double flowerDownPos = 0.31;
    double flowerUpPos = 0.9;

    // ==========================================
    // INTAKE
    // ==========================================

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

    // ==========================================
    // TURRET AIMING
    // ==========================================

    private static final double NO_TARGET_CENTER_TIMEOUT_SECONDS = 3.5;

    private TurretAimController aimController;
    private final ElapsedTime noTargetTimer = new ElapsedTime();

    private final TurretAimController.AllianceTarget allianceTarget =
            TurretAimController.AllianceTarget.BLUE_HIVES;

    // ==========================================
    // MAIN
    // ==========================================

    @Override
    public void runOpMode() {

        // ==========================================
        // DRIVE HARDWARE
        // ==========================================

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

        // ==========================================
        // INTAKES
        // ==========================================

        intake1 = hardwareMap.get(DcMotorEx.class, "intake1");
        intake2 = hardwareMap.get(DcMotor.class, "intake2");

        intake1.setDirection(DcMotorEx.Direction.REVERSE);
        intake2.setDirection(DcMotor.Direction.REVERSE);

        intake1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intake2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        intake1.setPower(0);
        intake2.setPower(0);

        // ==========================================
        // FLOWER
        // ==========================================

        flower = hardwareMap.get(Servo.class, "flower");
        flower.setPosition(flowerUpPos);

        ShooterController shooter = new ShooterController(hardwareMap);

        // ==========================================
        // TURRET
        // ==========================================

        turretS = hardwareMap.get(Servo.class, "turretS");
        turretS.setPosition(turretSPos);

        aimController = new TurretAimController(
                hardwareMap,
                allianceTarget
        );

        waitForStart();

        if (isStopRequested()) {
            return;
        }

        // ==========================================
        // START LIMELIGHT
        // ==========================================

        aimController.start();
        noTargetTimer.reset();

        // ==========================================
        // MAIN LOOP
        // ==========================================

        double targetTicks = 0;
        while (opModeIsActive()) {

            // ==========================================
            // FLYWHEEL TARGET CONTROLS
            // ==========================================

            if (gamepad2.dpad_left) {
                targetTicks = 980;
            } else if (gamepad2.dpad_right) {
                targetTicks = 0;
            } else if (gamepad2.dpad_up || gamepad2.a) {
                targetTicks += 1;
            } else if (gamepad2.dpad_down || gamepad2.b) {
                targetTicks -= 1;
            } else if (gamepad2.left_trigger > 0.2) {
                targetTicks = 1050;
            }
            shooter.updateTicksPerSecond(targetTicks);
            targetTicks = shooter.getTargetTicks();

            // ==========================================
            // INTAKE 1 CONTROLS
            // ==========================================

            intake1Vel = intake1.getVelocity();

            if (gamepad1.right_bumper) {
                intake1Power = intakepower;
                intakeStatus = INTAKE_STATUS.INTAKE_STARTED;
                intake2.setPower(-0.15);
                intakeOn = true;

            } else if (gamepad1.left_bumper) {
                intake1Power = 0;
                intakeStatus = INTAKE_STATUS.INTAKE_STOPPED;
                intakeOn = false;

            } else if (gamepad1.right_trigger > 0.12) {
                intake1Power = -intakepower;
            }

            intake1.setPower(intake1Power);

            // ==========================================
            // INTAKE 2 CONTROLS
            // ==========================================

            if (gamepad2.right_bumper) {
                intake2.setPower(0.8);
                intake1.setPower(intakepower);

            } else if (gamepad2.left_bumper) {
                intake2.setPower(0);
                intakeOn = true;

            } else if (gamepad2.right_trigger > 0.12) {
                intake2.setPower(-intakepower);
            }

            // ==========================================
            // FLOWER CONTROLS
            // ==========================================

            if (gamepad2.x) {
                flower.setPosition(flowerUpPos);

            } else if (gamepad2.y) {
                flower.setPosition(flowerDownPos);
            }

            // ==========================================
            // INTAKE JAM MONITORING
            // ==========================================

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

            // ==========================================
            // MANUAL TURRET ADJUSTMENT
            // ==========================================

            if (gamepad1.dpad_up) {
                turretSPos += 0.001;

            } else if (gamepad1.dpad_down) {
                turretSPos -= 0.001;

            } else if (gamepad1.dpad_right) {
                turretSPos = 0.5;
            }

            turretSPos = Range.clip(
                    turretSPos,
                    RobotConstants.SERVO_LEFT_180_POS,
                    RobotConstants.SERVO_RIGHT_180_POS
            );

            boolean manualTurretInput =
                    gamepad1.dpad_up
                            || gamepad1.dpad_down
                            || gamepad1.dpad_right;

            if (manualTurretInput) {

                double manualAngle =
                        (turretSPos - RobotConstants.SERVO_FORWARD_0_POS)
                                / RobotConstants.POS_PER_DEGREE;

                aimController.setTurretAngleDeg(manualAngle);
                noTargetTimer.reset();
            }

            // ==========================================
            // AUTOMATIC GOAL AIMING
            // ==========================================

            TurretAimController.AimStatus aimStatus =
                    aimController.update();

            if (aimStatus.hasTarget) {

                noTargetTimer.reset();
                turretSPos = aimStatus.servoPosition;

            } else if (noTargetTimer.seconds()
                    >= NO_TARGET_CENTER_TIMEOUT_SECONDS) {

                aimController.centerTurret();
                turretSPos = RobotConstants.SERVO_FORWARD_0_POS;
            }

            // ==========================================
            // DRIVE CONTROLS
            // ==========================================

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

            // ==========================================
            // TELEMETRY
            // ==========================================

            telemetry.addLine("========== FLYWHEELS ==========");

            telemetry.addData("Flywheel target/main/top (ticks/s)", "%.0f / %.0f / %.0f",
                    targetTicks, shooter.getMainTicks(), shooter.getSecondTicks());
            telemetry.addData("Battery", "%.2f V", shooter.getVoltage());
            telemetry.addData("Intake 1", intake1.getVelocity());
            telemetry.addData("Intake On?", intakeOn);
            telemetry.addData("Intake Status", intakeStatus);

            telemetry.addLine("");
            telemetry.addData("Alliance", "BLUE");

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

        // ==========================================
        // SHUTDOWN
        // ==========================================

        shooter.stop();
        aimController.stop();

        intake1.setPower(0);
        intake2.setPower(0);
    }
}
