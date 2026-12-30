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

@TeleOp(name = "simple", group = "Linear OpMode")
public class simple extends LinearOpMode {

    public DcMotor rf = null;
    public DcMotor rb = null;
    public DcMotor lf = null;
    public DcMotor lb = null;

    public DcMotorEx intake1 = null;
    public DcMotor intake2 = null;

    public Servo flower = null;
    public Servo blocker = null;
    public DcMotorEx shooterMain = null;
    public DcMotorEx shooterTop = null;
    public Servo turretS = null;

    // ==========================================
    // TUNED FLYWHEEL PIDF COEFFICIENTS
    // ==========================================

    private static final double KP1 = 4.0;
    private static final double KI1 = 0.05;
    private static final double KD1 = 0.00;
    private static final double KF1 = 14.0;
    public double targetVelocity1 = 910;

    private static final double KP2 = 1.7;
    private static final double KI2 = 0.10;
    private static final double KD2 = 0.00;
    private static final double KF2 = 13.65;
    public double targetVelocity2 = 1230;

    // ==========================================
    // FLYWHEEL TARGET VELOCITIES
    // ==========================================

    public double velocity = 0;
    public double velocity2 = 0;

    // Diagonal camera distance in inches and encoder velocities in ticks per second.
    private static final double NEAR_IN = 64.0;
    private static final double FAR_IN = 74.9;
    private static final double NEAR_TICKS = 910.0;
    private static final double FAR_TICKS = 980.0;
    private static final double TOP_RATIO = 1230.0 / NEAR_TICKS;
    private static final double FLYWHEEL_HOLD_SECONDS = 1.5;

    private static double mainVelocityForDistance(double inches) {
        double fraction = Range.clip((inches - NEAR_IN) / (FAR_IN - NEAR_IN), 0.0, 1.0);
        return NEAR_TICKS + fraction * (FAR_TICKS - NEAR_TICKS);
    }

    // ==========================================
    // SERVO POSITIONS
    // ==========================================

    double turretSPos = 0.5;

    double flowerDownPos = 0.335;
    double flowerUpPos = 0.88;

    double blockerBlockPos = 0.23;
    double blockerOpenPos = 0.61;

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
    private static final double POWER_STEP = 0.05;
    private double intakePower = 0.70;
    private double shootingPower = 0.70;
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
            TurretAimController.AllianceTarget.RED_HIVES;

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
        // FLOWER & BLOCKER SERVOS
        // ==========================================

        flower = hardwareMap.get(Servo.class, "flower");
        flower.setPosition(flowerUpPos);

        blocker = hardwareMap.get(Servo.class, "blocker");
        blocker.setPosition(blockerBlockPos);



        // ==========================================
        // MAIN FLYWHEEL (ENCODER PIDF)
        // ==========================================

        shooterMain = hardwareMap.get(DcMotorEx.class, "shooterMain");
        shooterMain.setDirection(DcMotorEx.Direction.REVERSE);
        shooterMain.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooterMain.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(KP1, KI1, KD1, KF1));
        shooterMain.setVelocity(0);

        // ==========================================
        // BACK FLYWHEEL (ENCODER PIDF)
        // ==========================================

        shooterTop = hardwareMap.get(DcMotorEx.class, "shooterTop");
        shooterTop.setDirection(DcMotorSimple.Direction.FORWARD);
        shooterTop.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooterTop.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(KP2, KI2, KD2, KF2));
        shooterTop.setVelocity(0);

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

        boolean autoSpeed = false;
        double lastAutoVelocity = 0.0;
        ElapsedTime sinceValidDistance = new ElapsedTime();
        boolean leftHeld = gamepad2.dpad_left;
        boolean intakeAdjustHeld = gamepad1.x || gamepad1.b;
        boolean shootAdjustHeld = gamepad1.y || gamepad1.a;
        while (opModeIsActive()) {
            boolean left = gamepad2.dpad_left;
            boolean startAuto = left && !leftHeld;
            leftHeld = left;

            if (gamepad2.dpad_right) {
                autoSpeed = false;
                velocity = 0;
                velocity2 = 0;
            } else if (startAuto) {
                autoSpeed = true;
            } else if (gamepad2.dpad_up) {
                autoSpeed = false;
                velocity += 10;
            } else if (gamepad2.dpad_down) {
                autoSpeed = false;
                velocity = Math.max(0, velocity - 10);
            } else if (gamepad2.a) {
                autoSpeed = false;
                velocity2 += 10;
            } else if (gamepad2.b) {
                autoSpeed = false;
                velocity2 = Math.max(0, velocity2 - 10);
            } else if (gamepad2.left_trigger > 0.2) {
                autoSpeed = false;
                velocity = 1050;
                velocity2 = 1280;
            }

            // ==========================================
            // INTAKE 1 & 2 CONTROLS & BLOCKER SERVO
            // ==========================================

            intake1Vel = intake1.getVelocity();

            // Gamepad 1: tune the two motor power settings independently, once per tap.
            boolean xPressed = gamepad1.x;
            boolean bPressed = gamepad1.b;
            boolean yPressed = gamepad1.y;
            boolean aPressed = gamepad1.a;
            if (!intakeAdjustHeld && xPressed != bPressed) {
                intakePower = Range.clip(intakePower + (bPressed ? POWER_STEP : -POWER_STEP), 0, 1);
            }
            if (!shootAdjustHeld && yPressed != aPressed) {
                shootingPower = Range.clip(shootingPower + (yPressed ? POWER_STEP : -POWER_STEP), 0, 1);
            }
            intakeAdjustHeld = xPressed || bPressed;
            shootAdjustHeld = yPressed || aPressed;

            // Remember the collection state separately from the temporary shooting override.
            boolean shooting = gamepad2.right_bumper;
            if (gamepad1.left_bumper) {
                intake1Power = 0;
                intakeStatus = INTAKE_STATUS.INTAKE_STOPPED;
                intakeOn = false;
            } else if (gamepad1.right_bumper) {
                if (!intakeOn) intakeStatus = INTAKE_STATUS.INTAKE_STARTED;
                intakeOn = true;
            } else if (gamepad1.right_trigger > 0.12) {
                intakeOn = false;
                intakeStatus = INTAKE_STATUS.INTAKE_STOPPED;
                intake1Power = -0.8;
            }
            if (intakeOn) intake1Power = intakePower;
            else if (shooting) intake1Power = 0;
            intake1.setPower(shooting ? shootingPower : intake1Power);

            // Gamepad 2 Intake 2 & Blocker Servo controls
            if (shooting) {
                intake2.setPower(shootingPower);
                blocker.setPosition(blockerOpenPos); // UNBLOCK (0.61)

            } else if (gamepad2.left_bumper) {
                intake2.setPower(0);
                blocker.setPosition(blockerBlockPos); // BLOCK (0.23)

            } else if (gamepad2.right_trigger > 0.12) {
                intake2.setPower(-0.8);
                blocker.setPosition(blockerBlockPos); // BLOCK (0.23)

            } else {
                intake2.setPower(0);
                blocker.setPosition(blockerBlockPos); // BLOCK (0.23)
            }

            // ==========================================
            // FLOWER CONTROLS (GAMEPAD 2)
            // ==========================================

//            double flowerPosition = 0.5;
            if (gamepad2.x) {
                flower.setPosition(flowerUpPos);

            } else if (gamepad2.y) {
                flower.setPosition(flowerDownPos);

            }
//            flower.setPosition(flowerPosition);

            // ==========================================
            // INTAKE JAM MONITORING
            // ==========================================

            if (shooting) {
                // Feed load is not a collection jam. Recheck spin-up when collection resumes.
                intakeStatus = intakeOn ? INTAKE_STATUS.INTAKE_STARTED : INTAKE_STATUS.INTAKE_STOPPED;
            } else if (intakeStatus == INTAKE_STATUS.INTAKE_STARTED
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

            turretS.setPosition(turretSPos);

            boolean validDistance = aimStatus.connected && aimStatus.hasTarget
                    && Double.isFinite(aimStatus.distanceIn) && aimStatus.distanceIn > 0;
            // Bridge brief vision gaps without reusing a target after a manual stop.
            if (!autoSpeed) {
                lastAutoVelocity = 0.0;
            } else {
                if (validDistance) {
                    lastAutoVelocity = mainVelocityForDistance(aimStatus.distanceIn);
                    sinceValidDistance.reset();
                } else if (sinceValidDistance.seconds() >= FLYWHEEL_HOLD_SECONDS) {
                    lastAutoVelocity = 0.0;
                }
                // Stay spun up between targets only while distance control is armed.
                velocity = Math.max(NEAR_TICKS, lastAutoVelocity);
                velocity2 = velocity * TOP_RATIO;
            }
            shooterMain.setVelocity(velocity);
            shooterTop.setVelocity(velocity2);

            // ==========================================
            // DRIVE CONTROLS (GAMEPAD 1)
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

            String speedMode;
            if (!autoSpeed) {
                speedMode = velocity == 0 && velocity2 == 0 ? "OFF" : "MANUAL";
            } else if (validDistance) {
                speedMode = "AUTO";
            } else {
                speedMode = lastAutoVelocity > 0 ? "AUTO - holding speed" : "AUTO - minimum speed";
            }
            telemetry.addData("Flywheels (GP2 D-pad left auto, right stop)", speedMode);
            if (validDistance) {
                telemetry.addData("Distance (in)", "%.2f", aimStatus.distanceIn);
            } else {
                telemetry.addData("Distance (in)", "N/A");
            }

            telemetry.addLine("========== FLYWHEELS (PIDF) ==========");

            telemetry.addData("Flywheel 1 PIDF", "P: %.2f | I: %.2f | D: %.2f | F: %.2f", KP1, KI1, KD1, KF1);
            telemetry.addData("Flywheel 1 Target", velocity);
            telemetry.addData("Flywheel 1 Actual", shooterMain.getVelocity());
            telemetry.addData("Flywheel 1 Error", velocity - shooterMain.getVelocity());

            telemetry.addLine("");

            telemetry.addData("Flywheel 2 PIDF", "P: %.2f | I: %.2f | D: %.2f | F: %.2f", KP2, KI2, KD2, KF2);
            telemetry.addData("Flywheel 2 Target", velocity2);
            telemetry.addData("Flywheel 2 Actual", shooterTop.getVelocity());
            telemetry.addData("Flywheel 2 Error", velocity2 - shooterTop.getVelocity());

            telemetry.addLine("");
            telemetry.addData("Intake power (GP1 X-/B+)", "%.2f", intakePower);
            telemetry.addData("Shoot feed (GP1 A-/Y+)", "%.2f", shootingPower);
            telemetry.addData("Intake 1 power", "%.2f", intake1.getPower());
            telemetry.addData("Intake 1", intake1.getVelocity());
            telemetry.addData("Intake On?", intakeOn);
            telemetry.addData("Intake Status", intakeStatus);

            telemetry.addLine("");
            telemetry.addData("Aim Status", aimStatus.statusText);
            telemetry.addData("Limelight Connected", aimStatus.connected);
            telemetry.addData("Has Target", aimStatus.hasTarget);
            telemetry.addData("Aligned", aimStatus.aligned);
            telemetry.addData("Flower Servo", flower.getPosition());
            telemetry.addData("Blocker Servo", blocker.getPosition() == blockerOpenPos ? "OPEN (0.61)" : "BLOCKED (0.23)");

            telemetry.update();
        }

        // ==========================================
        // SHUTDOWN
        // ==========================================

        aimController.stop();

        shooterMain.setVelocity(0);
        shooterTop.setVelocity(0);

        intake1.setPower(0);
        intake2.setPower(0);
    }
}
