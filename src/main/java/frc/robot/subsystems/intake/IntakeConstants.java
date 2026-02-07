package frc.robot.subsystems.intake;

import com.ctre.phoenix6.configs.TalonFXConfiguration;

import com.marswars.subsystem.MwConstants;
import com.marswars.util.FxMotorConfig;
import com.marswars.util.FxMotorConfig.FxMotorType;

import edu.wpi.first.math.util.Units;

public class IntakeConstants extends MwConstants {

    public enum IntakeStates {
        IDLE, // Retracted and rollers off
        AUTO_PICKUP, // auto pick up NOT MADE YET
        PICKUP, // roller on deployed
        REVERSE;
    }

    // Intake Constants

    public final String INTAKE_LOGGING_PREFIX = "Roller";
    public final int INTAKE_ID = 1; // ID here;
    public final boolean INTAKE_INVERTED = false; // true or false;
    public final double INTAKE_GEAR_RATIO = 1.0; // gear ratio here ex 1.0;
    public final double INTAKE_WHEEL_RADIUS_METERS = Units.inchesToMeters(1); // must be in meters ex:Units.inchesToMeters(3);
    public final double INTAKE_WHEEL_MASS_KG = 1.0; // kg, approximate;
    public final double INTAKE_WHEEL_INERTIA =
            0.5
                    * INTAKE_WHEEL_MASS_KG
                    * Math.pow(INTAKE_WHEEL_RADIUS_METERS, 2.0); // kg m^2, approximate
    public final FxMotorConfig INTAKE_MOTOR_CONFIG = new FxMotorConfig();



    // Control Setpoints
    public final double INTAKE_DUTY_CYCLE = 0.5; // power here; // 50% power for shooting

    public IntakeConstants() {
        // RollerConstants
        INTAKE_MOTOR_CONFIG.can_id = INTAKE_ID;
        INTAKE_MOTOR_CONFIG.motor_type = FxMotorType.X60; // NEEDS TO BE CHANGED
        INTAKE_MOTOR_CONFIG.canbus_name = "rio";
        INTAKE_MOTOR_CONFIG.config = new TalonFXConfiguration();
    }
}