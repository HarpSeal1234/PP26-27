package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
@Disabled
// small * 1.6 = big
@TeleOp(name = "Tele",group = "Linear OpMode")
public class Tele extends LinearOpMode {
    public DcMotor rf = null;
    public DcMotor rb = null;
    public DcMotor lf = null;
    public DcMotor lb = null;
    public DcMotorEx intake1 = null;
    public DcMotor intake2 = null;
    public Servo flower = null;
    public Servo turretS = null;
//    public Servo linear = null;
    double turretSPos = 0.5;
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

        intake1 = hardwareMap.get(DcMotorEx.class,"intake1");
        intake2 = hardwareMap.get(DcMotor.class,"intake2");
        intake1.setDirection(DcMotorEx.Direction.REVERSE);
        intake2.setDirection(DcMotor.Direction.REVERSE);
        intake1.setVelocity(intake1Vel);

        flower = hardwareMap.get(Servo.class,"flower");
        flower.setPosition(flowerUpPos);

        ShooterController shooter = new ShooterController(hardwareMap);

        turretS = hardwareMap.get(Servo.class,"turretS");
        turretS.setPosition(turretSPos);

        waitForStart();

        double targetTicks = 0;
        while (opModeIsActive()) {
            intake1Vel = intake1.getVelocity();
            if (gamepad2.dpad_left) {
                targetTicks = 1000;
            } else if (gamepad2.dpad_right) {
                targetTicks = 0;
            } else if (gamepad2.dpad_up || gamepad2.x) {
                targetTicks += 1;
            } else if (gamepad2.dpad_down || gamepad2.y) {
                targetTicks -= 1;
            }
            shooter.updateTicksPerSecond(targetTicks);
            targetTicks = shooter.getTargetTicks();

/*
            if (gamepad2.right_bumper){
                linearPos = 0;
            } else if (gamepad2.left_bumper) {
                linearPos = 0.3;
            }
            linear.setPosition(linearPos);
            */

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

            if (gamepad2.right_bumper) {
                intake2.setPower(0.8);
                intake1.setPower(0.8);
                intakeOn = true;

            } else if (gamepad2.left_bumper) {
                intake2.setPower(0);
            } else if (gamepad2.right_trigger>0.12) {
                intake2.setPower(-0.8);
            }

            if (gamepad2.a){
                flower.setPosition(flowerUpPos);
            } else if (gamepad2.b) {
                flower.setPosition(flowerDownPos);
            }

            if (intakeStatus == INTAKE_STATUS.INTAKE_STARTED && intake1Vel > 800) {
                intakeStatus = INTAKE_STATUS.INTAKE_NEED_TO_BE_MONITORED;
            } else if (intakeStatus == INTAKE_STATUS.INTAKE_NEED_TO_BE_MONITORED && intake1Vel < 200) {
                intakeStatus = INTAKE_STATUS.INTAKE_MONITORING;
                intakeTimer.reset();
            } else if (intakeStatus == INTAKE_STATUS.INTAKE_MONITORING && intake1Vel < 400 && intakeTimer.milliseconds() > 50) {
                intakeStatus = INTAKE_STATUS.INTAKE_JAMMED;
            } else if (intakeStatus == INTAKE_STATUS.INTAKE_JAMMED) {
                intake1Power = 0;
                intakeOn = false;
                intakeTimer.reset();
                intakeStatus = INTAKE_STATUS.INTAKE_STOPPED;
            }

            if (gamepad1.dpad_up){
                turretSPos = turretSPos + 0.001;
            } else if (gamepad1.dpad_down) {
                turretSPos = turretSPos - 0.001;
            } else if (gamepad1.dpad_right) {
                turretSPos = 0.5;
            }
            turretS.setPosition(turretSPos);

            double y = -gamepad1.left_stick_y;
            double x = gamepad1.left_stick_x;
            double rx = gamepad1.right_stick_x;
            double rfP = y - x - rx;
            double rbP = y + x - rx;
            double lfP = y + x + rx;
            double lbP = y - x + rx;
            rf.setPower(Range.clip(rfP,-1,1));
            rb.setPower(Range.clip(rbP,-1,1));
            lf.setPower(Range.clip(lfP,-1,1));
            lb.setPower(Range.clip(lbP,-1,1));
//

            telemetry.addData("Flywheel target/main/top (ticks/s)", "%.0f / %.0f / %.0f",
                    targetTicks, shooter.getMainTicks(), shooter.getSecondTicks());
            telemetry.addData("intake1",intake1.getVelocity());
            telemetry.addData("intake on? :",intakeOn);
            telemetry.addData("status: ",intakeStatus);
            telemetry.addData("turretPos",turretSPos);
            telemetry.update();
        }
        shooter.stop();
    }
}