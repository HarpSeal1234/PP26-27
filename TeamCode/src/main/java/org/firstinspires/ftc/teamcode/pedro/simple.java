package org.firstinspires.ftc.teamcode.pedro;
import static org.firstinspires.ftc.teamcode.pedro.OrcaConstants.flywheel2PIDF;
import static org.firstinspires.ftc.teamcode.pedro.OrcaConstants.flywheelPIDF;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

//@Disabled
// small * 1.6 = big
@TeleOp(name = "simple",group = "Linear OpMode")
public class simple extends LinearOpMode {
    public DcMotor test = null;
    public double power = 0;

    @Override
    public void runOpMode() {
        test = hardwareMap.get(DcMotor.class, "test");
        test.setDirection(DcMotor.Direction.REVERSE);
        test.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        waitForStart();

        while (opModeIsActive()) {
            if (gamepad2.dpad_up) {
                power = power + 0.01;
            } else if (gamepad2.dpad_right) {
                power = 0;
            } else if (gamepad2.dpad_down) {
                power = power - 0.01;
            }
            test.setPower(power);

            telemetry.addData("power: ",power);
            telemetry.update();
        }
    }
}