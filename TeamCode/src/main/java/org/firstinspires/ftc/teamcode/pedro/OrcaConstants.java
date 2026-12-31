package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.hardware.PIDFCoefficients;

public class OrcaConstants {
    public final static PIDFCoefficients flywheelPIDF = new PIDFCoefficients(1.5,0,0.1,13.6);
    public final static PIDFCoefficients flywheel2PIDF = new PIDFCoefficients(1.7,0.2,0.0,13.65);
    public final static double FLOWER_DOWN = 0.335;
    public final static double FLOWER_UP = 0.88;
    public final static double INTAKE_POWER = 0.8;
    public final static double BLOCKER_BLOCK = 0.23;
    public final static double BLOCKER_OPEN = 0.61;
    public final static double HOOD_UP = 0.52;
    public final static double HOOD_DOWN = 0.6;

}
