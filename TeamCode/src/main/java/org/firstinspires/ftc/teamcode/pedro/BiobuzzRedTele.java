package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "BIOBUZZ RED TELE", group = "BIOBUZZ")
public class BiobuzzRedTele extends BaseBiobuzzTele {
    public BiobuzzRedTele() {
        super(TurretAimController.AllianceTarget.RED_HIVES, "RED (Tags 30-37)");
    }
}
