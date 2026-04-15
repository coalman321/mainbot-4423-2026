package frc.robot.subsystems.climber;

import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.SlotConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.marswars.mechanisms.MotorConfig;
import com.marswars.mechanisms.MotorConfig.TalonMotorType;
import com.marswars.subsystem.MwConstants;
import com.marswars.util.PhoenixUtil;
import edu.wpi.first.math.util.Units;

public class ClimberConstants extends MwConstants {

    public enum ClimberStates {
        READY,
        CLIMBING_UP,
        STOWED,
        ADJUST_POS,
        ADJUST_NEG,
        IDLE,
        PROFILE
    }

    public final boolean CLIMBER_INVERTED = false;
    public final int CLIMBER_MOTOR_ID = 12;

    // Climber Mech Configs
    public final double CLIMBER_GEAR_RATIO = 840.0;
    public final double ARM_LENGTH_METERS = Units.inchesToMeters(5.895);
    public final double ARM_MASS_KG = Units.lbsToKilograms(115.0);
    public final double MIN_ANGLE_RAD = Units.degreesToRadians(-20.0);
    public final double MAX_ANGLE_RAD = Units.degreesToRadians(120.0);

    public final MotorConfig CLIMBER_MOTOR_CONFIG = new MotorConfig();

    // Climber targets and measurements
    public final double READY_TARGET_ANGLE_RAD = Units.degreesToRadians(110.0);
    public final double CLIMB_TARGET_ANGLE_RAD = Units.degreesToRadians(-10.0);
    public final double STOWED_ANGLE_RAD = Units.degreesToRadians(0);

    public final double CLIMBER_VOLTAGE_FF = 0.0;

    // Climber tolerances
    public final double READY_TOLERANCE_RAD = Units.degreesToRadians(1.0);
    public final double CLIMB_TOLERANCE_RAD = Units.degreesToRadians(2.0);
    public final double STOW_TOLERANCE_RAD = Units.degreesToRadians(2.0);

    // Climber adjustments
    public final double CLIMBER_ADJUST_POS_DC = 0.3;
    public final double CLIMBER_ADJUST_NEG_DC = -0.3;

    public final SlotConfigs CLIMBER_POSITION_GAINS =
            new SlotConfigs()
                    .withKP(200.0)
                    .withKI(10.0)
                    .withKD(0.0)
                    .withKS(0.0)
                    .withKV(0.0)
                    .withKA(0.0);

    public ClimberConstants() {
        CLIMBER_MOTOR_CONFIG.can_id = CLIMBER_MOTOR_ID;
        CLIMBER_MOTOR_CONFIG.motor_type = TalonMotorType.X60;
        CLIMBER_MOTOR_CONFIG.canbus_name = "rio";
        TalonFXConfiguration config = new TalonFXConfiguration();
        config.Slot0 = Slot0Configs.from(CLIMBER_POSITION_GAINS);
        config.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        config.MotorOutput.Inverted = PhoenixUtil.toInvertedValue(CLIMBER_INVERTED);
        CLIMBER_MOTOR_CONFIG.apply(config);
    }
}
