package frc.robot.subsystems.climber;

import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.SlotConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.marswars.subsystem.MwConstants;
import com.marswars.util.FxMotorConfig;
import com.marswars.util.FxMotorConfig.FxMotorType;
import edu.wpi.first.math.util.Units;

public class ClimberConstants extends MwConstants {

    public enum ClimberStates {
        READY,
        CLIMBING_UP,
        IDLE,
        PROFILE
    }

    public final double READY_TARGET_ANGLE_HUMAN = 120.0;
    public final double CLIMB_TARGET_ANGLE_HUMAN = 30.0;
    public final double STOWED_ANGLE_HUMAN = 0.0;

    public final boolean CLIMBER_INVERTED = false;
    public final int CLIMBER_MOTOR_ID = 49;

    // Climber Mech Configs
    public final double CLIMBER_GEAR_RATIO = 100.0;
    public final double ARM_LENGTH_METERS = Units.inchesToMeters(5.895);
    public final double ARM_MASS_KG = Units.lbsToKilograms(115.0);
    public final double MIN_ANGLE_RAD = Units.degreesToRadians(0.0);
    public final double MAX_ANGLE_RAD = Units.degreesToRadians(180 - STOWED_ANGLE_HUMAN);

    public final FxMotorConfig CLIMBER_MOTOR_CONFIG = new FxMotorConfig();

    // Climber targets and measurements
    public final double READY_TARGET_ANGLE_RAD =
            Units.degreesToRadians(180 - READY_TARGET_ANGLE_HUMAN);
    public final double CLIMB_TARGET_ANGLE_RAD =
            Units.degreesToRadians(180 - CLIMB_TARGET_ANGLE_HUMAN);
    public final double STOWED_ANGLE_RAD = Units.degreesToRadians(180 - STOWED_ANGLE_HUMAN);

    public final double CLIMBER_VOLTAGE_FF = 0.0;

    // Climber tolerances
    public final double READY_TOLERANCE_RAD = Units.degreesToRadians(2.0);
    public final double CLIMB_TOLERANCE_RAD = Units.degreesToRadians(2.0);

    public final SlotConfigs CLIMBER_POSITION_GAINS =
            new SlotConfigs()
                    .withKP(10.0)
                    .withKI(5.0)
                    .withKD(0.0)
                    .withKS(0.0)
                    .withKV(0.0)
                    .withKA(0.0);

    public ClimberConstants() {
        CLIMBER_MOTOR_CONFIG.can_id = CLIMBER_MOTOR_ID;
        CLIMBER_MOTOR_CONFIG.motor_type = FxMotorType.X60;
        CLIMBER_MOTOR_CONFIG.canbus_name = "rio";
        CLIMBER_MOTOR_CONFIG.config = new TalonFXConfiguration();
        CLIMBER_MOTOR_CONFIG.config.Slot0 = Slot0Configs.from(CLIMBER_POSITION_GAINS);
    }
}
