package frc.robot.subsystems.intake;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.marswars.subsystem.MwConstants;
import com.marswars.util.FxMotorConfig;
import com.marswars.util.FxMotorConfig.FxMotorType;

public class IntakeConstants extends MwConstants {

    public enum IntakeStates {
        IDLE, // Retracted and rollers off
        DEPLOY, // deploying
        DEPLOYED,
        AUTO_PICKUP, // auto pick up NOT MADE YET
        PICKUP, // roller on deployed
        RETRACT, // retracting rollers off
        RETRACTED,
        REVERSE; // roller reversed deployed
    }

    // Intake Constants
    public final String INTAKE_LOGGING_PREFIX = "Roller";
    public final int INTAKE_ID = 1; // ID here;
    public final boolean INTAKE_INVERTED = false; // true or false;
    public final double INTAKE_GEAR_RATIO = 1.0; // gear ratio here ex 1.0;
    public final double INTAKE_WHEEL_RADIUS_METERS =
            0.0572; // must be in meters ex:Units.inchesToMeters(3);
    public final double INTAKE_WHEEL_MASS_KG = 1.0; // kg, approximate;
    public final double INTAKE_WHEEL_INERTIA =
            0.5
                    * INTAKE_WHEEL_MASS_KG
                    * Math.pow(INTAKE_WHEEL_RADIUS_METERS, 2.0); // kg m^2, approximate
    public final FxMotorConfig INTAKE_MOTOR_CONFIG = new FxMotorConfig();

    // Arm Constants
    public final String ARM_LOGGING_PREFIX = "Arm";
    public final int ARMID = 1; // ID here;
    public final double ARM_LENGTH = 0.28702; // in meters
    public final double ARM_MASS = 1.41203305; // in kg
    public final double ARM_MIN_ANGLE = 0; // in radians
    public final double ARM_MAX_ANGLE = 1.5708; // in radians
    public final boolean ARM_INVERTED = false; // true or false;
    public final double ARM_GEAR_RATIO = 1; // gear ratio here ex 1.0;
    public final FxMotorConfig ARM_MOTOR_CONFIG = new FxMotorConfig();

    // Control Setpoints
    public final double ARM_RETRACT_POSITION = 0; // IN RADIANS
    public final double ARM_PICKUP_POSITION = 1.5708; // IN RADIANS
    public final double ARM_HOLD_DOWN_DUTY_CYCLE = 0.1; // power NEEDS TO BE CHANGED
    public final double ARM_HOLD_UP_DUTY_CYCLE = -0.1; // power NEEDS TO BE CHANGED
    public final double INTAKE_DUTY_CYCLE = 0.5; // power here; // 50% power for shooting
    public final double ARM_DUTY_CYCLE = 0.5; // power here;

    public IntakeConstants() {
        // RollerConstants
        INTAKE_MOTOR_CONFIG.can_id = INTAKE_ID;
        INTAKE_MOTOR_CONFIG.motor_type = FxMotorType.X60; // NEEDS TO BE CHANGED
        INTAKE_MOTOR_CONFIG.canbus_name = "rio";
        INTAKE_MOTOR_CONFIG.config = new TalonFXConfiguration();
        // ArmConstants
        ARM_MOTOR_CONFIG.can_id = ARMID;
        ARM_MOTOR_CONFIG.motor_type = FxMotorType.X60;
        INTAKE_MOTOR_CONFIG.canbus_name = "rio";
        INTAKE_MOTOR_CONFIG.config = new TalonFXConfiguration();
    }
}
