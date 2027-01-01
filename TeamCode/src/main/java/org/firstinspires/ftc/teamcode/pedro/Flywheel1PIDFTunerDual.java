package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.net.DatagramPacket;
import java.net.DatagramSocket;
import java.net.InetAddress;
import java.nio.charset.StandardCharsets;
import java.util.Locale;

@TeleOp(name = "Flywheel 1 PIDF Tuner (Dual Run)", group = "Tuning")
public class Flywheel1PIDFTunerDual extends LinearOpMode {

    // --- Flywheel 1 (Active Tuning Target) ---
    private DcMotorEx flywheel1;
    private double kP1 = 4.0;
    private double kI1 = 0.05;
    private double kD1 = 0.00;
    private double kF1 = 14.0;
    private double targetVelocity1 = 910;

    // --- Flywheel 2 (Runs Simultaneously with Fixed PIDF) ---
    private DcMotorEx flywheel2;
    private double kP2 = 1.7;
    private double kI2 = 0.1;
    private double kD2 = 0.0;
    private double kF2 = 13.65;
    private final double targetVelocity2 = 1230;

    private boolean motorsOn = false;


    private static final String LAPTOP_IP = "192.168.43.100"; // <-- CHANGE THIS to your laptop's IP
    private static final int UDP_PORT = 5005;
    private DatagramSocket udpSocket = null;
    private InetAddress laptopAddress = null;
    private String streamStatus = "Not initialized";

    private ElapsedTime runtime = new ElapsedTime();
    private ElapsedTime logTimer = new ElapsedTime();
    private final double LOG_INTERVAL_SEC = 0.1;

    // Button debounce flags
    private boolean lastUp = false, lastDown = false;
    private boolean lastLeft = false, lastRight = false;
    private boolean lastA = false, lastX = false, lastY = false;

    // Intake hardware
    private double intake1Power = 0;
    private double intake2Power = 0;
    private DcMotorEx intake1 = null;
    private DcMotor intake2 = null;

    @Override
    public void runOpMode() {
        // 1. Initialize Flywheels (Update config names to match your Robot Config)
        flywheel1 = hardwareMap.get(DcMotorEx.class, "shooterMain");
        flywheel2 = hardwareMap.get(DcMotorEx.class, "shooterTop");

        flywheel1.setDirection(DcMotorEx.Direction.REVERSE);

        // Reverse directions if needed:
        // flywheel1.setDirection(DcMotorEx.Direction.REVERSE);
        // flywheel2.setDirection(DcMotorEx.Direction.REVERSE);

        flywheel1.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        flywheel2.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        updateAllPIDF();

        // 2. Initialize Intakes
        intake1 = hardwareMap.get(DcMotorEx.class, "intake1");
        intake2 = hardwareMap.get(DcMotor.class, "intake2");
        intake1.setDirection(DcMotorEx.Direction.REVERSE);
        intake2.setDirection(DcMotor.Direction.REVERSE);

        initUdpStream();

        telemetry.addData("PC Stream", streamStatus);
        telemetry.update();

        waitForStart();
        runtime.reset();
        logTimer.reset();



        try {
            while (opModeIsActive()) {
                // --- Toggle Both Flywheels On/Off (A Button) ---
                if (gamepad1.a && !lastA) {
                    motorsOn = !motorsOn;
                }
                lastA = gamepad1.a;

                // --- Find Max Speed Test Mode (Hold B Button) ---
                if (gamepad1.b) {
                    flywheel1.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
                    flywheel2.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
                    flywheel1.setPower(1.0);
                    flywheel2.setPower(1.0);
                    telemetry.addLine("!!! MEASURING MAX VELOCITY (100% POWER) !!!");
                } else {
                    // Return to normal PID velocity control & re-apply custom PIDF gains
                    if (flywheel1.getMode() != DcMotorEx.RunMode.RUN_USING_ENCODER ||
                            flywheel2.getMode() != DcMotorEx.RunMode.RUN_USING_ENCODER) {
                        flywheel1.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
                        flywheel2.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
                        updateAllPIDF();
                    }

                    // --- Adjust Flywheel 1 Target Velocity (D-Pad Up / Down) ---
                    if (gamepad1.dpad_up && !lastUp) {
                        targetVelocity1 += 20;
                    }
                    if (gamepad1.dpad_down && !lastDown) {
                        targetVelocity1 = Math.max(0, targetVelocity1 - 20);
                    }
                    lastUp = gamepad1.dpad_up;
                    lastDown = gamepad1.dpad_down;


                    // --- Adjust Flywheel 1 kF (D-Pad Left / Right) ---
                    if (gamepad1.dpad_right && !lastRight) {
                        kF1 += 0.1;
                        updateAllPIDF();
                    }
                    if (gamepad1.dpad_left && !lastLeft) {
                        kF1 -= 0.1;
                        updateAllPIDF();
                    }
                    lastRight = gamepad1.dpad_right;
                    lastLeft = gamepad1.dpad_left;

                    // --- Adjust Flywheel 1 kP (X and Y Buttons) ---
                    if (gamepad1.y && !lastY) {
                        kP1 += 0.1;
                        updateAllPIDF();
                    }
                    if (gamepad1.x && !lastX) {
                        kP1 -= 0.1;
                        updateAllPIDF();
                    }
                    lastY = gamepad1.y;
                    lastX = gamepad1.x;

                    // Apply Velocity Commands to Both Motors Simultaneously
                    if (motorsOn) {
                        flywheel1.setVelocity(targetVelocity1);
                        flywheel2.setVelocity(targetVelocity2);
                    } else {
                        flywheel1.setVelocity(0);
                        flywheel2.setVelocity(0);
                    }
                }

                // --- Telemetry Readout ---
                double currVel1 = flywheel1.getVelocity();
                double currVel2 = flywheel2.getVelocity();

                if (logTimer.seconds() >= LOG_INTERVAL_SEC) {
                    sendVelocityPacket(runtime.seconds(), currVel1, currVel2);
                    logTimer.reset();
                }

                telemetry.addData("Motors State", gamepad1.b ? "MAX POWER TEST" : (motorsOn ? "BOTH ON" : "OFF"));
                telemetry.addLine("-----------------------------");
                telemetry.addData("FW1 (TUNING) Target / Curr", "%.0f / %.0f  (Err: %.0f)", targetVelocity1, currVel1, targetVelocity1 - currVel1);
                telemetry.addData("FW1 PIDF", "P: %.2f | I: %.2f | D: %.2f | F: %.2f", kP1, kI1, kD1, kF1);
                telemetry.addLine("-----------------------------");
                telemetry.addData("FW2 (FIXED)  Target / Curr", "%.0f / %.0f  (Err: %.0f)", targetVelocity2, currVel2, targetVelocity2 - currVel2);

                if (gamepad1.b) {
                    double recKf1 = (currVel1 > 0) ? (32767.0 / currVel1) : 0;
                    telemetry.addLine("-----------------------------");
                    telemetry.addData("FW1 Calculated Base kF", "%.2f", recKf1);
                }

                telemetry.addLine("\n[A] Both On/Off | [Hold B] Max Speed | [D-Pad U/D] FW1 Vel | [D-Pad L/R] FW1 kF | [X/Y] FW1 kP");
                telemetry.update();

                // --- Intake Controls ---
                if (gamepad1.right_bumper) {
                    intake1Power = 0.8;
                    intake2Power = 0.0;
                } else if (gamepad1.left_bumper) {
                    intake1Power = 0;
                    intake2Power = 0;
                } else if (gamepad1.left_trigger > 0.12) {
                    intake1Power = -0.8;
                    intake2Power = 0;
                } else if (gamepad1.right_trigger > 0.12) {
                    intake1Power = 0.7;
                    intake2Power = 0.7;
                }
                intake1.setPower(intake1Power);
                intake2.setPower(intake2Power);
            }
        } finally {
            if (udpSocket != null && !udpSocket.isClosed()) {
                udpSocket.close();

            }
        }
    }

    private void initUdpStream() {
        try {
            udpSocket = new DatagramSocket();
            laptopAddress = InetAddress.getByName(LAPTOP_IP);
            streamStatus = "Streaming to " + LAPTOP_IP + ":" + UDP_PORT;
        } catch (Exception e) {
            streamStatus = "UDP Err: " + e.getMessage();
        }
    }

    private void sendVelocityPacket(double timeSec, double vel1, double vel2) {
        if (udpSocket == null || laptopAddress == null) return;
        try {
            double activeTarget1 = motorsOn ? targetVelocity1 : 0;
            double activeTarget2 = motorsOn ? targetVelocity2 : 0;
            String msg = String.format(Locale.US, "%.2f,%.1f,%.1f,%.1f,%.1f\n",
                    timeSec, activeTarget1, vel1, activeTarget2, vel2);
            byte[] buf = msg.getBytes(StandardCharsets.UTF_8);
            DatagramPacket packet = new DatagramPacket(buf, buf.length, laptopAddress, UDP_PORT);
            udpSocket.send(packet);
        } catch (Exception e) {
            streamStatus = "Send Err: " + e.getMessage();
        }
    }


    private void updateAllPIDF() {
        kP1 = Math.max(0, kP1);
        kI1 = Math.max(0, kI1);
        kD1 = Math.max(0, kD1);
        kF1 = Math.max(0, kF1);

        flywheel1.setPIDFCoefficients(DcMotorEx.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(kP1, kI1, kD1, kF1));
        flywheel2.setPIDFCoefficients(DcMotorEx.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(kP2, kI2, kD2, kF2));
    }
}

