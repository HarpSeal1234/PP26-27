package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

@TeleOp(name = "Shooter Motor Direction Checker", group = "Tuning")
public class ShooterMotorDirectionChecker extends LinearOpMode {
    private static final double TEST_POWER = 0.10;
    private static final double BOOST_POWER = 0.20;
    private static final double PULSE_MS = 400;
    private static final int MIN_TICKS = 5;

    private static void prepare(DcMotorEx motor, DcMotor.Direction direction) {
        motor.setPower(0);
        motor.setDirection(direction);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    private static String result(int mainTicks, int topTicks) {
        if (Math.abs(mainTicks) < MIN_TICKS || Math.abs(topTicks) < MIN_TICKS) {
            return "Inconclusive: check motion, belts and encoders";
        }
        if ((mainTicks > 0) != (topTicks > 0)) {
            return "Opposite signs: check directions and encoder wiring";
        }
        return mainTicks > 0 ? "Both positive: verify physical shot direction"
                : "Both negative: check encoder wiring";
    }

    @Override
    public void runOpMode() {
        DcMotorEx main = hardwareMap.get(DcMotorEx.class, RobotConstants.SHOOTER_MAIN_MOTOR_NAME);
        DcMotorEx top = hardwareMap.get(DcMotorEx.class, RobotConstants.SHOOTER_TOP_MOTOR_NAME);
        prepare(main, RobotConstants.SHOOTER_MAIN_DIRECTION);
        prepare(top, RobotConstants.SHOOTER_TOP_DIRECTION);

        telemetry.addLine("Empty the shooter and keep clear of the flywheel and belts.");
        telemetry.addLine("GP1: hold A for shooterMain or X for shooterTop. B stops.");
        telemetry.addLine("Watch the shaft direction during each pulse.");
        telemetry.update();
        waitForStart();

        ElapsedTime pulse = new ElapsedTime();
        ElapsedTime still = new ElapsedTime();
        DcMotorEx active = null;
        boolean armed = false;
        int startMain = 0;
        int startTop = 0;
        String lastInput = "No GP1 test input yet";
        int pulses = 0;
        boolean previousA = gamepad1.a;
        boolean previousX = gamepad1.x;
        String mainResult = "Not tested";
        String topResult = "Not tested";

        try {
            while (opModeIsActive()) {
                boolean a = gamepad1.a;
                boolean x = gamepad1.x;
                boolean cancel = gamepad1.b || gamepad1.start || (a && x);
                if (active != null) {
                    boolean held = active == main ? a : x;
                    if (cancel || !held || pulse.milliseconds() >= PULSE_MS) {
                        active.setPower(0);
                        lastInput += " for " + Math.round(pulse.milliseconds()) + " ms";
                        int dm = main.getCurrentPosition() - startMain;
                        int dt = top.getCurrentPosition() - startTop;
                        String summary = cancel ? "Cancelled"
                                : "Main " + dm + " / Top " + dt + " | " + result(dm, dt);
                        if (active == main) mainResult = summary;
                        else topResult = summary;
                        active = null;
                        still.reset();
                    }
                }

                double mainSpeed = main.getVelocity();
                double topSpeed = top.getVelocity();
                if (active != null || Math.abs(mainSpeed) > 10 || Math.abs(topSpeed) > 10) {
                    still.reset();
                }
                boolean stopped = still.milliseconds() >= 300;
                boolean pressed = (a && !previousA) || (x && !previousX);
                previousA = a;
                previousX = x;
                if (pressed) {
                    String button = a ? "A" : "X";
                    if (cancel) lastInput = button + " blocked: release B, Start and other buttons";
                    else if (!stopped) lastInput = button + " blocked: wait for Ready, then press again";
                    else if (!armed) lastInput = button + " blocked: release A and X first";
                }
                if (active == null && armed && !cancel && stopped && pressed) {
                    startMain = main.getCurrentPosition();
                    startTop = top.getCurrentPosition();
                    active = a ? main : top;
                    double testPower = gamepad1.right_bumper ? BOOST_POWER : TEST_POWER;
                    pulse.reset();
                    active.setPower(testPower);
                    pulses++;
                    lastInput = (a ? "A: main" : "X: top") + " commanded "
                            + Math.round(testPower * 100) + "%";
                }
                // Require a fresh press after PLAY, a timeout, or a rejected request.
                armed = active == null && !cancel && !a && !x && stopped;

                telemetry.addData("State", active != null ? (active == main ? "Pulsing main" : "Pulsing top")
                        : armed ? "Ready" : "Release buttons and wait for shaft to stop");
                telemetry.addData("GP1", "A=%b X=%b B=%b RB=%b", a, x, gamepad1.b, gamepad1.right_bumper);
                telemetry.addData("Last input", "%s | pulses: %d", lastInput, pulses);
                telemetry.addLine("Hold A main or X top | release or B to stop | 400 ms max");
                telemetry.addLine("10% normally | hold RB before A or X for 20%");
                telemetry.addData("Main / top directions", "%s / %s", main.getDirection(), top.getDirection());
                telemetry.addData("Main / top ticks per second", "%.0f / %.0f", mainSpeed, topSpeed);
                telemetry.addData("A test (ticks)", mainResult);
                telemetry.addData("X test (ticks)", topResult);
                telemetry.update();
                sleep(10);
            }
        } finally {
            main.setPower(0);
            top.setPower(0);
        }
    }
}
