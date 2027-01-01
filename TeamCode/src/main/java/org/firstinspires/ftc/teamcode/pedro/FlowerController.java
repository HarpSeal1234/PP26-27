
package org.firstinspires.ftc.teamcode.pedro;

import static org.firstinspires.ftc.teamcode.pedro.OrcaConstants.FLOWER_DOWN;
import static org.firstinspires.ftc.teamcode.pedro.OrcaConstants.FLOWER_UP;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class FlowerController {

    private final Servo flower;


    public FlowerController(HardwareMap hardwareMap) {

        flower = hardwareMap.get(Servo.class, RobotConstants.FLOWER_SERVO_NAME);

        flower.setPosition(RobotConstants.AUTO_FLOWER_UP_POSITION);
    }

    public void up() {
        flower.setPosition(RobotConstants.AUTO_FLOWER_UP_POSITION);
    }

    public void down() {
        flower.setPosition(RobotConstants.AUTO_FLOWER_DOWN_POSITION);
    }

    public double getPosition() {
        return flower.getPosition();
    }
}
