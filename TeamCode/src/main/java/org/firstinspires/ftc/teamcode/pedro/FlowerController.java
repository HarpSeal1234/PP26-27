
package org.firstinspires.ftc.teamcode.pedro;

import static org.firstinspires.ftc.teamcode.pedro.OrcaConstants.FLOWER_DOWN;
import static org.firstinspires.ftc.teamcode.pedro.OrcaConstants.FLOWER_UP;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class FlowerController {

    private final Servo flower;


    public FlowerController(HardwareMap hardwareMap) {

        flower = hardwareMap.get(Servo.class, "flower");

        flower.setPosition(FLOWER_UP);
    }

    public void up() {
        flower.setPosition(FLOWER_UP);
    }

    public void down() {
        flower.setPosition(FLOWER_DOWN);
    }

    public double getPosition() {
        return flower.getPosition();
    }
}
