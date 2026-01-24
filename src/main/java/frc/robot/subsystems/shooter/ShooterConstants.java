package frc.robot.subsystems.shooter;

import com.ctre.phoenix6.configs.SlotConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.marswars.subsystem.MwConstants;
import com.marswars.util.FxMotorConfig;
import com.marswars.util.FxMotorConfig.FxMotorType;
import com.marswars.util.PhoenixUtil;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.util.Units;

public class ShooterConstants extends MwConstants {

    public enum ShooterStates {
        IDLE,
        REDUCED_SPEED,
        SPIN_UP,
        SCORING,
        PASSING,
        DUMP,
        PROFILE
    }

    // Shooter Mech Configs
    public final int SHOOTER_ID = 10;
    public final boolean SHOOTER_INVERTED = false;
    public final double SHOOTER_GEAR_RATIO = 1.0;
    public final double SHOOTER_WHEEL_RADIUS_METERS = Units.inchesToMeters(3);
    public final double SHOOTER_WHEEL_MASS_KG = 2.3; // kg, approximate
    public final double SHOOTER_WHEEL_INERTIA =
            0.5
                    * SHOOTER_WHEEL_MASS_KG
                    * Math.pow(SHOOTER_WHEEL_RADIUS_METERS, 2.0); // kg m^2, approximate
    public final FxMotorConfig SHOOTER_MOTOR_CONFIG = new FxMotorConfig();
    public final Translation3d HUB =
            new Translation3d(
                    Units.inchesToMeters(182.11),
                    Units.inchesToMeters(158.84),
                    Units.inchesToMeters(58));
    public final double LAUNCH_HIEGHT = 0.2;
    public final double LAUNCH_ANGLE = Units.degreesToRadians(70);

    // Indexer Mech Config
    public final int INDEXER_ID = 11;
    public final boolean INDEXER_INVERTED = false;
    public final double INDEXER_GEAR_RATIO = 1.0;
    public final FxMotorConfig INDEX_MOTOR_CONFIG = new FxMotorConfig();

    // Control Setpoints
    public final double SHOOT_DUTY_CYCLE_REDUCED = 0.5; // 50% power for shooting
    public final double INDEXER_DUTY_CYCLE = 0.5; // 30% power for indexing
    public final double INDEXER_DUTY_CYCLE_DUMP = -0.7;
    public final double TRACTION_EFF_SHOOTER = 1.0;

    public final SlotConfigs SHOOTER_VELOCITY_GAINS =
            new SlotConfigs()
                    .withKP(3.0)
                    .withKI(0.0)
                    .withKD(0.0)
                    .withKS(0.0)
                    .withKV(0.12)
                    .withKA(0.0);

    public ShooterConstants() {
        INDEX_MOTOR_CONFIG.can_id = INDEXER_ID;
        INDEX_MOTOR_CONFIG.motor_type = FxMotorType.X60;
        INDEX_MOTOR_CONFIG.canbus_name = "rio";
        INDEX_MOTOR_CONFIG.config = new TalonFXConfiguration();
        SHOOTER_MOTOR_CONFIG.can_id = SHOOTER_ID;
        SHOOTER_MOTOR_CONFIG.motor_type = FxMotorType.X60;
        SHOOTER_MOTOR_CONFIG.canbus_name = "rio";
        SHOOTER_MOTOR_CONFIG.config = new TalonFXConfiguration();
        SHOOTER_MOTOR_CONFIG.config.MotorOutput.Inverted =
                PhoenixUtil.toInvertedValue(SHOOTER_INVERTED);
    }
}
