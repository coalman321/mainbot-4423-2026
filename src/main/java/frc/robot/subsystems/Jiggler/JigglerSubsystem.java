package frc.robot.subsystems.Jiggler;

import com.marswars.subsystem.MwSubsystem;
import com.marswars.subsystem.SubsystemIoBase;
import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkMaxConfig;
import dev.doglog.DogLog;
import frc.robot.subsystems.Jiggler.JigglerConstants.JigglerStates;
import java.util.Arrays;
import java.util.List;

public class JigglerSubsystem extends MwSubsystem<JigglerStates, JigglerConstants> {
    private static JigglerSubsystem instance_ = null;

    public static JigglerSubsystem getInstance() {
        if (instance_ == null) {
            instance_ = new JigglerSubsystem();
        }
        return instance_;
    }

    // Declare motor classes
    private SparkMax JigglerMotor;
    private SparkMaxConfig JigglerConfig;
    private RelativeEncoder jigglerSensor;
    private SparkClosedLoopController jigglerControl;

    // PROFILE tunables / manual setpoint
    private double profileSetpoint = 0.0;
    private double jigglerTotalAdjustment = 0.0;

    public JigglerSubsystem() {
        super(JigglerStates.IDLE, new JigglerConstants());

        // Initialize the SPARKFLEX and get encoder and closed loop controller
        JigglerMotor =
                new SparkMax(
                        CONSTANTS.JIGGLER_ID,
                        com.revrobotics.spark.SparkLowLevel.MotorType.kBrushless);

        JigglerConfig = new SparkMaxConfig();

        // Configure encoder conversion factors
        JigglerConfig.encoder.positionConversionFactor(1).velocityConversionFactor(1);

        // Invert motor if needed
        JigglerConfig.inverted(CONSTANTS.JIGGLER_INVERTED);

        // Apply configuration to motor
        JigglerMotor.configure(
                JigglerConfig, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);

        // Get encoder and controller from motor
        jigglerSensor = JigglerMotor.getEncoder();
        jigglerControl = JigglerMotor.getClosedLoopController();

        // Set initial state
        system_state_ = JigglerStates.IDLE;
        setTargetDutyCycle(CONSTANTS.IDLE_DC);
    }

    public void handleStateTransitions(JigglerStates wanted) {
        system_state_ = wanted;
    }

    @Override
    public void updateLogic(double timestamp) {
        // Handle state-based motor control
        switch (system_state_) {
            default:
            case IDLE:
                setTargetDutyCycle(CONSTANTS.IDLE_DC);
                break;
            case FORWARD:
                setTargetDutyCycle(CONSTANTS.JIGGLER_DUTY_CYCLE + jigglerTotalAdjustment);
                break;
            case REVERSE:
                setTargetDutyCycle(-CONSTANTS.JIGGLER_DUTY_CYCLE - jigglerTotalAdjustment);
                break;
            case PROFILE:
                setTargetDutyCycle(profileSetpoint);
                break;
        }

        // Setup Data Logging
        DogLog.log(getSubsystemKey() + "State", system_state_);
        DogLog.log(getSubsystemKey() + "Velocity", jigglerSensor.getVelocity());
        DogLog.log(getSubsystemKey() + "ControlOutput", JigglerMotor.getAppliedOutput());
        DogLog.log(getSubsystemKey() + "ControlMotorCurrent", JigglerMotor.getOutputCurrent());
        DogLog.log(getSubsystemKey() + "MotorTemperature", JigglerMotor.getMotorTemperature());
        DogLog.log(getSubsystemKey() + "BussVoltage", JigglerMotor.getBusVoltage());
        DogLog.log(getSubsystemKey() + "Adjustment", jigglerTotalAdjustment);
    }

    public void setTargetDutyCycle(double DC) {
        jigglerControl.setSetpoint(DC, ControlType.kDutyCycle);
    }

    public void setTargetVelocity(double vel) {
        jigglerControl.setSetpoint(vel, ControlType.kVelocity, ClosedLoopSlot.kSlot1);
    }

    public void setTargetVoltage(double vel) {
        jigglerControl.setSetpoint(vel, ControlType.kVoltage);
    }

    public void adjustJigglerSpeedPos() {
        jigglerTotalAdjustment += CONSTANTS.JIGGLER_ADJUSTMENT;
        if (jigglerTotalAdjustment > CONSTANTS.JIGGLER_MAX_ADJUSTMENT) {
            jigglerTotalAdjustment = CONSTANTS.JIGGLER_MAX_ADJUSTMENT;
        }
    }

    public void adjustJigglerSpeedNeg() {
        jigglerTotalAdjustment -= CONSTANTS.JIGGLER_ADJUSTMENT;
        if (jigglerTotalAdjustment < -0.2) {
            jigglerTotalAdjustment = -0.2;
        }
    }

    @Override
    public List<SubsystemIoBase> getIos() {
        return Arrays.asList();
    }

    @Override
    public void reset() {
        system_state_ = JigglerStates.IDLE;
    }
}
