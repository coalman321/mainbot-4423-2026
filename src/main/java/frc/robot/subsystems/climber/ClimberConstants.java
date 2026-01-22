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
    public final int CLIMBER_ID = 1;
    public final boolean CLIMBER_INVERTED = false;
    public final double CLIMBER_GEAR_RATIO = 1.0;
    public final double DRUM_RADIUS_METERS = Units.inchesToMeters(1.0);
    public final double CARRIAGE_MASSS_KG = Units.lbsToKilograms(1.0);
    public final double MAX_EXTENSION = 1.0;
    public final double RIGGING_RATIO = 1.0;

    public final FxMotorConfig CLIMBER_MOTOR_CONFIG = new FxMotorConfig();
}
