package frc.robot.subsystems.Pickup;

import com.marswars.subsystem.MwSubsystem;
import com.marswars.subsystem.SubsystemIoBase;
import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.config.SparkFlexConfig;
import dev.doglog.DogLog;
import frc.robot.subsystems.Pickup.PickupConstants.PickupStates;
import java.util.Arrays;
import java.util.List;

public class PickupSubsystem extends MwSubsystem<PickupStates, PickupConstants> {
    private static PickupSubsystem instance_ = null;

    public static PickupSubsystem getInstance() {
        if (instance_ == null) {
            instance_ = new PickupSubsystem();
        }
        return instance_;
    }

    // Declare motor classes
    private SparkFlex pickupMotor;
    private SparkFlexConfig pickupConfig;
    private SparkClosedLoopController pickupControl;
    private RelativeEncoder pickupSensor;

    private SparkFlex followerMotor;
    private SparkFlexConfig followerConfig;
    private SparkClosedLoopController followerControl;
    private RelativeEncoder followerSensor;
    // set default velocity gains
    private double VelKp_ = CONSTANTS.VEL_KP;
    private double VelKi_ = CONSTANTS.VEL_KI;
    private double VelKd_ = CONSTANTS.VEL_KD;
    private double VelKs_ = CONSTANTS.VEL_KS;
    private double VelKv_ = CONSTANTS.VEL_KV;
    private double VelKa_ = CONSTANTS.VEL_KA;

    // PROFILE tunables / manual setpoint
    private double profileSetpoint = 0.0;

    public PickupSubsystem() {
        super(PickupStates.IDLE, new PickupConstants());

        // Initialize the SPARKFLEX and get encoder and closed loop controller
        pickupMotor =
                new SparkFlex(
                        CONSTANTS.PICKUP_ID,
                        com.revrobotics.spark.SparkLowLevel.MotorType.kBrushless);

        pickupConfig = new SparkFlexConfig();
        pickupControl = pickupMotor.getClosedLoopController();
        pickupSensor = pickupMotor.getEncoder();

        pickupConfig.disableFollowerMode(); // disable follower mode
        pickupConfig.closedLoop.feedbackSensor(
                FeedbackSensor.kPrimaryEncoder); // Use motor feedback sensor
        pickupConfig.secondaryCurrentLimit(CONSTANTS.MOTOR_CURRENT_LIMIT);
        pickupConfig.smartCurrentLimit(CONSTANTS.MOTOR_CURRENT_LIMIT);

        // pickupConfig.apply(Presets.REV_Vortex); // DEBUG??
        /*
         * Configure encoder conversion factors
         * Technically not needed as using integrated encoder and unity gear ratio
         */
        pickupConfig.encoder.positionConversionFactor(1).velocityConversionFactor(1);

        // Configure closed loop control
        // kSlot 1 is velocity control
        pickupConfig
                .closedLoop
                .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
                .p(VelKp_, ClosedLoopSlot.kSlot1)
                .i(VelKi_, ClosedLoopSlot.kSlot1)
                .d(VelKd_, ClosedLoopSlot.kSlot1);
        // .feedForward
        // .kS(VelKs_, ClosedLoopSlot.kSlot1) // Constant offset in Volts
        // .kV(VelKv_, ClosedLoopSlot.kSlot1) // Velocity feedforward gain Volts / RPM
        // .kA(VelKa_, ClosedLoopSlot.kSlot1); // Accelertion feedford gain Volts / RPM/sec

        pickupConfig.inverted(CONSTANTS.PICKUP_INVERTED);

        pickupMotor.configure(
                pickupConfig, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
        // pickupConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

        followerMotor =
                new SparkFlex(
                        CONSTANTS.PICKUP_ID_FOLLOWER,
                        com.revrobotics.spark.SparkLowLevel.MotorType.kBrushless);

        followerConfig = new SparkFlexConfig();
        followerControl = followerMotor.getClosedLoopController();
        followerSensor = followerMotor.getEncoder();

        followerConfig.disableFollowerMode(); // disable follower mode
        followerConfig.closedLoop.feedbackSensor(
                FeedbackSensor.kPrimaryEncoder); // Use motor feedback sensor
        followerConfig.secondaryCurrentLimit(CONSTANTS.MOTOR_CURRENT_LIMIT);

        // pickupConfig.apply(Presets.REV_Vortex); // DEBUG??
        /*
         * Configure encoder conversion factors
         * Technically not needed as using integrated encoder and unity gear ratio
         */
        followerConfig.encoder.positionConversionFactor(1).velocityConversionFactor(1);

        // Configure closed loop control
        // kSlot 1 is velocity control
        followerConfig
                .closedLoop
                .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
                .p(VelKp_, ClosedLoopSlot.kSlot1)
                .i(VelKi_, ClosedLoopSlot.kSlot1)
                .d(VelKd_, ClosedLoopSlot.kSlot1);
        // .feedForward
        // .kS(VelKs_, ClosedLoopSlot.kSlot1) // Constant offset in Volts
        // .kV(VelKv_, ClosedLoopSlot.kSlot1) // Velocity feedforward gain Volts / RPM
        // .kA(VelKa_, ClosedLoopSlot.kSlot1); // Accelertion feedford gain Volts / RPM/sec

        followerConfig.inverted(CONSTANTS.PICKUP_FOLLOWER_INVERTED);

        followerMotor.configure(
                pickupConfig, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
        // pickupConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

        // Set initial conditions

        system_state_ = PickupStates.IDLE; // REMOVED FOR DEBUG
        setTargetDutyCycle(CONSTANTS.IDLE_DC); // REMOVED FOR DEBUG

        // Set up governor gain tuning interface
        DogLog.tunable(
                getSubsystemKey() + "Pickup/KS",
                VelKs_,
                (val) -> {
                    VelKs_ = val;
                    setKs();
                });

        DogLog.tunable(
                getSubsystemKey() + "Pickup/KV",
                VelKv_,
                (val) -> {
                    VelKv_ = val;
                    setKv();
                });

        DogLog.tunable(
                getSubsystemKey() + "Pickup/KA",
                VelKa_,
                (val) -> {
                    VelKa_ = val;
                    setKa();
                });

        DogLog.tunable(
                getSubsystemKey() + "Pickup/KP",
                VelKp_,
                (val) -> {
                    VelKp_ = val;
                    setKp();
                });

        DogLog.tunable(
                getSubsystemKey() + "Pickup/KI",
                VelKi_,
                (val) -> {
                    VelKi_ = val;
                    setKi();
                });

        DogLog.tunable(
                getSubsystemKey() + "Pickup/KD",
                VelKd_,
                (val) -> {
                    VelKd_ = val;
                    setKd();
                });

        // Manual setpoint for PROFILE Mode
        DogLog.tunable(
                getSubsystemKey() + "Pickup/VelSetpoint",
                profileSetpoint,
                (val) -> {
                    profileSetpoint = val;
                    if (system_state_ == PickupStates.PROFILE) {
                        setTargetVelocity(profileSetpoint);
                    }
                });

        DogLog.tunable(
                getSubsystemKey() + "Pickup/DCSetpoint",
                profileSetpoint,
                (val) -> {
                    profileSetpoint = val;
                    if (system_state_ == PickupStates.PROFILE) {
                        setTargetDutyCycle(profileSetpoint);
                    }
                });
    }

    public void handleStateTransitions(PickupStates wanted) {
        system_state_ = wanted;
    }

    @Override
    public void updateLogic(double timestamp) {
        // if manual setpoint is enabled use it directly

        switch (system_state_) {
            default:
            case IDLE:
                setTargetDutyCycle(CONSTANTS.IDLE_DC);
                break;
            case PICKUP:
                setTargetVelocity(CONSTANTS.PICKUP_SPEED);
                // setTargetDutyCycle(CONSTANTS.INTAKE_DUTY_CYCLE);
                break;
            case REVERSE:
                setTargetVelocity(CONSTANTS.REVERSE_SPEED);
                // setTargetDutyCycle(-CONSTANTS.INTAKE_DUTY_CYCLE);
                break;
            case PROFILE:
                break;
        }

        // Setup Data Logging
        DogLog.log(getSubsystemKey() + "State", system_state_);
        DogLog.log(getSubsystemKey() + "Velocity", pickupSensor.getVelocity());
        DogLog.log(getSubsystemKey() + "TargetVelocity", pickupControl.getSetpoint());
        DogLog.log(getSubsystemKey() + "ControlOutput", pickupMotor.getAppliedOutput());
        DogLog.log(getSubsystemKey() + "ControlMotorCurrent", pickupMotor.getOutputCurrent());
        DogLog.log(getSubsystemKey() + "ControlType", pickupControl.getControlType());
        DogLog.log(getSubsystemKey() + "MotorTemperature", pickupMotor.getMotorTemperature());
        DogLog.log(getSubsystemKey() + "BussVoltage", pickupMotor.getBusVoltage());

        DogLog.log(getSubsystemKey() + "Slot", pickupControl.getSelectedSlot());

        // // read current velocity from the motor encoder if available, fallback to
        // // pickupSensor
        // double currentVelocity = 0.0;
        // if (pickupMotor != null) {
        // try {
        // currentVelocity = pickupMotor.getEncoder().getVelocity();
        // } catch (Exception e) {
        // currentVelocity = pickupSensor != null ? pickupSensor.getVelocity() : 0.0;
        // }
        // } else if (pickupSensor != null) {
        // currentVelocity = pickupSensor.getVelocity();
        // }

    }

    public void setTargetDutyCycle(double DC) {
        pickupControl.setSetpoint(DC, ControlType.kDutyCycle);
    }

    public void setTargetVelocity(double vel) {
        pickupControl.setSetpoint(vel, ControlType.kVelocity, ClosedLoopSlot.kSlot1);
    }

    public void setTargetVoltage(double vel) {
        pickupControl.setSetpoint(vel, ControlType.kVoltage);
    }

    @Override
    public List<SubsystemIoBase> getIos() {
        return Arrays.asList();
    }

    @Override
    public void reset() {
        system_state_ = PickupStates.IDLE;
    }

    /** called to update velocity Kp term */
    public void setKp() {
        pickupConfig.closedLoop.p(VelKp_, ClosedLoopSlot.kSlot1);
        pickupMotor.configure(
                pickupConfig, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
    }

    /** called to update velocity Ki term */
    public void setKi() {
        pickupConfig.closedLoop.i(VelKi_, ClosedLoopSlot.kSlot1);
        pickupMotor.configure(
                pickupConfig, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
    }

    /** called to update velocity Kd term */
    public void setKd() {
        pickupConfig.closedLoop.d(VelKd_, ClosedLoopSlot.kSlot1);

        pickupMotor.configure(
                pickupConfig, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
    }

    /** called to update velocity feedforward contant term */
    public void setKs() {
        pickupConfig.closedLoop.feedForward.kS(VelKs_, ClosedLoopSlot.kSlot1);
        // .kV(VelKv_, ClosedLoopSlot.kSlot1)
        pickupMotor.configure(
                pickupConfig, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
    }

    /** called to update velocity feedforward velocity term */
    public void setKv() {
        pickupConfig.closedLoop.feedForward.kV(VelKv_, ClosedLoopSlot.kSlot1);
        pickupMotor.configure(
                pickupConfig, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
    }

    /** called to update velocity feedforward acceleration term */
    public void setKa() {
        pickupConfig.closedLoop.feedForward.kA(VelKa_, ClosedLoopSlot.kSlot1);
        pickupMotor.configure(
                pickupConfig, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
    }
}
