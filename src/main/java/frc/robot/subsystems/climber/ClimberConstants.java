package frc.robot.subsystems.climber;

import com.marswars.subsystem.MwConstants;
import com.marswars.util.FxMotorConfig;
import edu.wpi.first.math.util.Units;

public class ClimberConstants extends MwConstants {

    public enum ClimberStates {
        CLIMBING_UP,
        CLIMBING_DOWN,
        IDLE
    }

    // Climber Mech Configs
    public final boolean CLIMBER_INVERTED = false;
    public final double CLIMBER_GEAR_RATIO = 20.0;
    public final double ARM_LENGTH_METERS = Units.inchesToMeters(0.0);
    public final double ARM_MASS_KG = Units.lbsToKilograms(0.0);
    public final double MIN_ANGLE_RAD = Units.degreesToRadians(0.0);
    public final double MAX_ANGLE_RAD = Units.degreesToRadians(0.0);

    public final FxMotorConfig CLIMBER_MOTOR_CONFIG = new FxMotorConfig();

    // Climber targets and measurements
    public final double CLIMB_TARGET_ANGLE_RAD = 0.0;
    public final double STOWED_ANGLE_RAD = 0.0;

    // Climber tolerances
    public final double ANGLE_TOLERANCE_RAD = 0.0;
    public final double CLIMB_TOLERANCE_RAD = 0.0;
    public final double HANG_TOLERANCE_RAD = 0.0;
    public final double RETRACT_TOLERANCE_RAD = 0.0;
}
