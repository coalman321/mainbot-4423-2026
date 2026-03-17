package frc.robot.subsystems.Jiggler;

import com.marswars.subsystem.MwConstants;

public class JigglerConstants extends MwConstants {

    public enum JigglerStates {
        IDLE, // Retracted and rollers off
        FORWARD, // roller on deployed
        REVERSE,
        PROFILE;
    }

    // Intake Constants

    public final int JIGGLER_ID = 15; // ID here;
    public final boolean JIGGLER_INVERTED = true; // true or false;

    final double IDLE_DC = 0.0;
    double JIGGLER_DUTY_CYCLE = 0.2; // power here; // 20% power for intaking
    double JIGGLER_SPEED = 500;
    double REVERSE_SPEED = -500;
    double JIGGLER_ADJUSTMENT = 0.03;
    double JIGGLER_MAX_ADJUSTMENT = 0.8;
    // public final double INTAKE_GEAR_RATIO = 1.0; // gear ratio here ex 1.0;

    // Control Setpoints
    public final double INTAKE_DUTY_CYCLE = 0.2; // power here; // 50% power for intaking

    public JigglerConstants() {
        // RollerConstants

    }
}
