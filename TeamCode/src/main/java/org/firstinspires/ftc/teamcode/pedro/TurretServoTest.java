/* Copyright (c) 2017 FIRST. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without modification,
 * are permitted (subject to the limitations in the disclaimer below) provided that
 * the following conditions are met:
 *
 * Redistributions of source code must retain the above copyright notice, this list
 * of conditions and the following disclaimer.
 *
 * Redistributions in binary form must reproduce the above copyright notice, this
 * list of conditions and the following disclaimer in the documentation and/or
 * other materials provided with the distribution.
 *
 * Neither the name of FIRST nor the names of its contributors may be used to endorse or
 * promote products derived from this software without specific prior written permission.
 *
 * NO EXPRESS OR IMPLIED LICENSES TO ANY PARTY'S PATENT RIGHTS ARE GRANTED BY THIS
 * LICENSE. THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
 * THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 * CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
 * OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

/*
 * This OpMode controls the Flower Intake servo using gamepad inputs.
 * INCREMENT sets how much to increase/decrease the servo position each cycle.
 * CYCLE_MS sets the update period.
 *
 * This code assumes a Servo configured with the name "flower_intake".
 */
@TeleOp(name = "Turret Servo", group = "Biobuzz")
public class TurretServoTest extends LinearOpMode {

    static final double INCREMENT   = 0.01;     // amount to slew servo each CYCLE_MS cycle
    static final int    CYCLE_MS    =   50;     // period of each cycle
    static final double MAX_POS     =  1.0;     // Maximum rotational position
    static final double MIN_POS     =  0.0;     // Minimum rotational position

    // Define class members
    Servo   servo;
    double  position = 0.5; // Start at halfway position

    @Override
    public void runOpMode() {

        // Connect to servo ("flower_intake")
        servo = hardwareMap.get(Servo.class, "turretS");

        // Wait for the start button
        telemetry.addData(">", "Press Start to control Servo with Gamepad.");
        telemetry.addData("Controls", "DPAD Up / Right Bumper : Increase position");
        telemetry.addData("Controls", "DPAD Down / Left Bumper : Decrease position");
        telemetry.update();
        waitForStart();

        // Control servo till stop pressed.
        while (opModeIsActive()) {

            // Adjust servo position using gamepad input
            if (gamepad1.dpad_up || gamepad1.right_bumper) {
                position += INCREMENT;
                if (position >= MAX_POS) {
                    position = MAX_POS;
                }
            } else if (gamepad1.dpad_down || gamepad1.left_bumper) {
                position -= INCREMENT;
                if (position <= MIN_POS) {
                    position = MIN_POS;
                }
            }

            // Display current position and controls on Telemetry
            telemetry.addData("Servo Position", "%5.2f", position);
            telemetry.addData("Controls", "DPAD Up / Right Bumper : Inc | DPAD Down / Left Bumper : Dec");
            telemetry.update();

            // Set the servo position and pause
            servo.setPosition(position);
            sleep(CYCLE_MS);
            idle();
        }

        // Signal done
        telemetry.addData(">", "Done");
        telemetry.update();
    }
}
