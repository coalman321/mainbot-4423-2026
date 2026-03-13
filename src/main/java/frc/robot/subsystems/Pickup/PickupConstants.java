package frc.robot.subsystems.Pickup;

import com.marswars.subsystem.MwConstants;

public class PickupConstants extends MwConstants {

    public enum PickupStates {
        IDLE, // Retracted and rollers off
        PICKUP, // roller on deployed
        REVERSE,
        PROFILE;
    }

    // Intake Constants

    public final int PICKUP_ID = 13; // ID here;
    public final boolean PICKUP_INVERTED = true; // true or false;
    public final int PICKUP_ID_FOLLOWER = 14;
    public final boolean PICKUP_FOLLOWER = true;
    public final boolean PICKUP_FOLLOWER_INVERTED = false;
    public final int MOTOR_CURRENT_LIMIT = 40;

    final double VEL_KP = 0.0002;
    final double VEL_KI = 0.000001;
    final double VEL_KD = 0.02;
    final double VEL_KS = 0.0;
    final double VEL_KV = 0.01;
    final double VEL_KA = 0.0;

    final double IDLE_DC = 0.0;
    double PICKUP_SPEED = 1000;
    double REVERSE_SPEED = -1000;
    // public final double INTAKE_GEAR_RATIO = 1.0; // gear ratio here ex 1.0;

    // Control Setpoints
    public final double INTAKE_DUTY_CYCLE = 0.2; // power here; // 50% power for intaking

    public PickupConstants() {
        // RollerConstants

    }
}
