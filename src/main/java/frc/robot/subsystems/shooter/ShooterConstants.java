package frc.robot.subsystems.shooter;

import com.ctre.phoenix6.configs.Slot1Configs;
import com.ctre.phoenix6.configs.SlotConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.marswars.mechanisms.MotorConfig;
import com.marswars.mechanisms.MotorConfig.TalonMotorType;
import com.marswars.subsystem.MwConstants;
import com.marswars.util.PhoenixUtil;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.util.Units;

public class ShooterConstants extends MwConstants {

    public enum ShooterStates {
        IDLE,
        REDUCED_SPEED,
        SPIN_UP,
        SHOOT,
        AUTO_SHOOT,
        RELEASE_BALLS,
        MANUAL,
        FORCE_SHOOT,
        FORCE_SHOOT_SPINUP,
        AUTO_SHOOT_SET_SPEED,
        AUTO_SHOOT_SET_SPINUP,
        PROFILE
    }

    // Shooter Mech Configs
    public final int SHOOTER_ID = 9;
    public final int SHOOTER_ID_FOLLOWER = 10;
    public final boolean SHOOTER_INVERTED = false;
    public final boolean SHOOTER_INVERTED_FOLLOWER = true;
    public final double SHOOTER_GEAR_RATIO = 1.0;
    public final double MAX_CURRENT_LIMIT = 40.0; // Amps

    public final double SHOOTER_WHEEL_RADIUS_METERS = Units.inchesToMeters(2);
    public final double SHOOTER_WHEEL_MASS_KG = 2.3; // kg, approximate
    public final double SHOOTER_WHEEL_INERTIA =
            0.5
                    * SHOOTER_WHEEL_MASS_KG
                    * Math.pow(SHOOTER_WHEEL_RADIUS_METERS, 2.0); // kg m^2, approximate
    public final MotorConfig SHOOTER_MOTOR_CONFIG = new MotorConfig();
    public final MotorConfig SHOOTER_MOTOR_CONFIG_FOLLOWER = new MotorConfig();

    // trajectory stuff
    public final Translation3d HUB =
            new Translation3d(
                    Units.inchesToMeters(182.11),
                    Units.inchesToMeters(158.84),
                    Units.inchesToMeters(65));
    public final Translation3d RIGHT_PASS = new Translation3d(3.06, 1.617, 0);
    public final Translation3d LEFT_PASS = new Translation3d(2.993, 5.838, 0);
    public final double LAUNCH_HEIGHT = 0.2;
    public final double LAUNCH_ANGLE_LONG = Units.degreesToRadians(50);
    public final double LAUNCH_ANGLE_SHORT = Units.degreesToRadians(70);

    public final double DISTANCE_FROM_HUB_TO_SCORE = 2.0;

    // Indexer Mech Config
    public final int INDEXER_ID = 11;
    public final boolean INDEXER_INVERTED = false;
    public final double INDEXER_GEAR_RATIO = 4.16;
    public final MotorConfig INDEX_MOTOR_CONFIG = new MotorConfig();

    // Control Setpoints
    public final double INDEXER_SHOOT_SPEED =
            Units.rotationsPerMinuteToRadiansPerSecond(1000); // ???
    public final double INDEXER_LOAD_SPEED =
            Units.rotationsPerMinuteToRadiansPerSecond(-1000); // ??? UNITS
    public final double SHOOT_DUTY_CYCLE_REDUCED = 0.3; // 50% power for shooting
    //     public final double INDEXER_DUTY_CYCLE = -0.2; // 30% power for indexing
    //     public final double INDEXER_DUTY_CYCLE_STORE = 0.2;
    public final double TRACTION_EFF_SHOOTER = 0.65;

    public final double SHOOTER_SPEED_FORCE = 465.0;
    public final double SHOOTER_SPEED__AUTO_SPEED = 480.0;

    // Adjustments
    public final double SHOOTER_ADJUSTMENTS_SPEED =
            Units.degreesToRadians(4.0); // adjustments(intial guess)
    public final double SHOOTER_ADJUSTMENTS_ANGLE = Units.degreesToRadians(2.0);
    public final double SHOOTER_ADJUSTMENTS_ANGLE_MAX = 200; // needs change later
    public final double SHOOTER_ADJUSTMENTS_SPEED_MAX = 200; // needs changed later
    public final double SHOOTING_SPEED_MINIMUM_VELOCITY =
            Units.rotationsPerMinuteToRadiansPerSecond(
                    500); // number subtracted from shooting speed for range flywheel speed can be
    public final double HEADING_ANGLE_TOLERANCE = Units.degreesToRadians(10);

    public final SlotConfigs SHOOTER_VELOCITY_GAINS =
            new SlotConfigs()
                    .withKP(0.4)
                    .withKI(0.0)
                    .withKD(0.0)
                    .withKS(0.073547) // volts
                    .withKV(0.113426) // volts per rps
                    .withKA(0.0);

    public final SlotConfigs INDEXER_VELOCITY_GAINS =
            new SlotConfigs()
                    .withKP(1.0)
                    .withKI(3.0)
                    .withKD(0.0)
                    .withKS(0.3405)
                    .withKV(0.1116)
                    .withKA(0.0);

    public ShooterConstants() {
        TalonFXConfiguration shooterConfig = new TalonFXConfiguration();
        TalonFXConfiguration shooterFollowerConfig = new TalonFXConfiguration();
        TalonFXConfiguration indexerConfig = new TalonFXConfiguration();
        INDEX_MOTOR_CONFIG.can_id = INDEXER_ID;
        INDEX_MOTOR_CONFIG.motor_type = TalonMotorType.X60;
        INDEX_MOTOR_CONFIG.canbus_name = "rio";
        indexerConfig.Slot1 = Slot1Configs.from(INDEXER_VELOCITY_GAINS);
        indexerConfig.CurrentLimits.StatorCurrentLimit = MAX_CURRENT_LIMIT;
        indexerConfig.CurrentLimits.StatorCurrentLimitEnable = true;
        indexerConfig.CurrentLimits.SupplyCurrentLimit = MAX_CURRENT_LIMIT;
        indexerConfig.CurrentLimits.SupplyCurrentLimitEnable = true;
        INDEX_MOTOR_CONFIG.apply(indexerConfig);

        SHOOTER_MOTOR_CONFIG.can_id = SHOOTER_ID;
        SHOOTER_MOTOR_CONFIG.motor_type = TalonMotorType.X60;
        SHOOTER_MOTOR_CONFIG.canbus_name = "rio";
        shooterConfig.MotorOutput.Inverted = PhoenixUtil.toInvertedValue(SHOOTER_INVERTED);
        shooterConfig.Slot1 = Slot1Configs.from(SHOOTER_VELOCITY_GAINS);
        shooterConfig.CurrentLimits.StatorCurrentLimit = MAX_CURRENT_LIMIT;
        shooterConfig.CurrentLimits.StatorCurrentLimitEnable = true;
        shooterConfig.CurrentLimits.SupplyCurrentLimit = MAX_CURRENT_LIMIT;
        shooterConfig.CurrentLimits.SupplyCurrentLimitEnable = true;
        SHOOTER_MOTOR_CONFIG.apply(shooterConfig);

        SHOOTER_MOTOR_CONFIG_FOLLOWER.can_id = SHOOTER_ID_FOLLOWER;
        SHOOTER_MOTOR_CONFIG_FOLLOWER.motor_type = TalonMotorType.X60;
        SHOOTER_MOTOR_CONFIG_FOLLOWER.canbus_name = "rio";
        shooterFollowerConfig.MotorOutput.Inverted =
                PhoenixUtil.toInvertedValue(SHOOTER_INVERTED_FOLLOWER);
        shooterFollowerConfig.CurrentLimits.StatorCurrentLimit = MAX_CURRENT_LIMIT;
        shooterFollowerConfig.CurrentLimits.StatorCurrentLimitEnable = true;
        shooterFollowerConfig.CurrentLimits.SupplyCurrentLimit = MAX_CURRENT_LIMIT;
        shooterFollowerConfig.CurrentLimits.SupplyCurrentLimitEnable = true;

        SHOOTER_MOTOR_CONFIG_FOLLOWER.apply(shooterFollowerConfig);
    }
}
