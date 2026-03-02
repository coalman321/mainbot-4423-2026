package frc.robot.subsystems.pickup;

import com.marswars.subsystem.MwConstants;

public class PickupConstants extends MwConstants {

    public enum PickupStates {
        IDLE, // Retracted and rollers off
        AUTO_PICKUP, // auto pick up NOT MADE YET
        PICKUP, // roller on deployed
        REVERSE,
        PROFILE;
    }

    // Intake Constants

    public final int PICKUP_ID = 13; // ID here;
    public final boolean PICKUP_INVERTED = false; // true or false;
    public final int PICKUP_ID_FOLLOWER = 14;
    public final boolean PICKUP_FOLLOWER = true;

    final double VEL_KP = 10.0;
    final double VEL_KI = 0.0;
    final double VEL_KD = 0.01;
    final double VEL_KS = 0.0;
    final double VEL_KV = 0.01;
    final double VEL_KA = 0.0;

    final double IDLE_DC = 0.1;
    double PICKUP_SPEED = 50;
    double REVERSE_SPEED = -50;
    // public final double INTAKE_GEAR_RATIO = 1.0; // gear ratio here ex 1.0;

    // Control Setpoints
    public final double INTAKE_DUTY_CYCLE = 0.5; // power here; // 50% power for intaking

    public PickupConstants() {
        // RollerConstants

    }
}
