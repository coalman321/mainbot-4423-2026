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

    final double VEL_KP = 0.0006;
    final double VEL_KI = 0.00001;
    final double VEL_KD = 0.06;
    final double VEL_KS = 0.0;
    final double VEL_KV = 0.0;
    final double VEL_KA = 0.0;

    final double IDLE_DC = 0.0;
    double PICKUP_SPEED = 1500;
    double REVERSE_SPEED = -1500;
    public final double INTAKE_GEAR_RATIO = 1.0 / 3.0; // gear ratio here ex 1.0;

    // Control Setpoint
    public final double INTAKE_DUTY_CYCLE = 0.2; // power here; // 50% power for intaking

    public PickupConstants() {
        // RollerConstants

    }
}
