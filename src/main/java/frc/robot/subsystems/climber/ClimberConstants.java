package frc.robot.subsystems.climber;

import com.marswars.subsystem.MwConstants;
import com.marswars.util.FxMotorConfig;
import edu.wpi.first.math.util.Units;

public class ClimberConstants extends MwConstants {

    public enum ClimberStates {
        EXTENDING,
        CLIMBING_UP,
        CLIMBING_DOWN,
        RETRACTING,
        IDLE
    }

    // Climber Mech Configs
    public final boolean CLIMBER_INVERTED = false;
    public final double CLIMBER_GEAR_RATIO = 20.0;
    public final double DRUM_RADIUS_METERS = Units.inchesToMeters(0.5);
    public final double CARRIAGE_MASSS_KG = Units.lbsToKilograms(115.0);
    public final double MAX_EXTENSION = Units.inchesToMeters(25.0);
    public final double RIGGING_RATIO = 1.0; // Unknown

    public final FxMotorConfig CLIMBER_MOTOR_CONFIG = new FxMotorConfig();

    // Climber Target
    public final double CLIMB_TARGET_HEIGHT_METERS = Units.inchesToMeters(27.0);

    // Tolerances
    public final double CLIMB_TOLERANCE_METERS = Units.inchesToMeters(1.0); // Probably incorrect
    public final double EXTENSION_TOLERANCE_METERS = Units.inchesToMeters(1.0); // Probably incorrect
    public final double HANG_TOLERANCE_METERS = Units.inchesToMeters(1.0); // Probably incorrect
    public final double RETRACT_TOLERANCE_METERS = Units.inchesToMeters(1.0); // Probably incorrect

    // Climber PID Values

    public ClimberConstants() {
        CLIMBER_MOTOR_CONFIG.config.Slot0.kP = 0.0; // Unknown
        CLIMBER_MOTOR_CONFIG.config.Slot0.kI = 0.0;
        CLIMBER_MOTOR_CONFIG.config.Slot0.kD = 0.0; // Unknown
    }
}
