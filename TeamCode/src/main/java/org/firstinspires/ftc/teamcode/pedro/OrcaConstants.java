package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.hardware.PIDFCoefficients;

public class OrcaConstants {
    public final static PIDFCoefficients flywheelPIDF = new PIDFCoefficients(1.5,0,0.1,13.6);/*new PIDFCoefficients(1.8, 0.1,0.5,13.65)*/
    public final static PIDFCoefficients flywheel2PIDF = new PIDFCoefficients(1.7,0.2,0.0,13.65);/*new PIDFCoefficients(7.25, 0.05,0,16.3)*/
    public final static double FLOWER_DOWN = 0.9;
    public final static double FLOWER_UP = 0.31;
    public final static double INTAKE_POWER = 0.8;


}
