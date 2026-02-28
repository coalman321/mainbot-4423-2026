package frc.robot.subsystems.Pickup;

import com.marswars.subsystem.MwSubsystem;
import com.marswars.subsystem.SubsystemIoBase;
import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.config.SparkFlexConfig;
import com.revrobotics.spark.config.SparkMaxConfig.Presets;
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

    // PickupConstants CONSTANTS = new PickupConstants();
    // PickupStates system_state_;

    private SparkFlex pickupMotor;
    private SparkClosedLoopController pickupControl;
    private RelativeEncoder pickupSensor;

    private double TargetVelocity;
    private SparkFlexConfig pickupConfig;

    // AdvantageScope tunables / manual setpoint
    private double teleopSetpoint = 0.0;
    private boolean useSetpoint = false;

    public PickupSubsystem() {
        super(PickupStates.IDLE, new PickupConstants());
        pickupConfig = new SparkFlexConfig();
        pickupMotor = new SparkFlex(
                CONSTANTS.PICKUP_ID,
                com.revrobotics.spark.SparkLowLevel.MotorType.kBrushless);

        pickupConfig.apply(Presets.REV_Vortex);
        pickupControl = pickupMotor.getClosedLoopController();
        pickupSensor = pickupMotor.getEncoder();

        pickupConfig.closedLoop
                .p(CONSTANTS.Vel_KP, ClosedLoopSlot.kSlot1)
                .i(CONSTANTS.Vel_KI, ClosedLoopSlot.kSlot1)
                .d(CONSTANTS.Vel_KD, ClosedLoopSlot.kSlot1).feedForward
                .kS(CONSTANTS.Vel_KS, ClosedLoopSlot.kSlot1)
                .kV(CONSTANTS.Vel_KV, ClosedLoopSlot.kSlot1)
                .kA(CONSTANTS.Vel_KA, ClosedLoopSlot.kSlot1);

        // pickupMotor.configure(
        //         pickupConfig, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);

        system_state_ = PickupStates.IDLE;
        setTargetDutyCycle(CONSTANTS.IDLE_DC);
        TargetVelocity = 0.0;
        DogLog.tunable(
                getSubsystemKey() + "Pickup/KS",
                CONSTANTS.Vel_KS,
                (val) -> { CONSTANTS.Vel_KS = val; setGains(); });

        DogLog.tunable(
                getSubsystemKey() + "Pickup/KV",
                CONSTANTS.Vel_KV,
                (val) -> { CONSTANTS.Vel_KV = val; setGains(); });

        DogLog.tunable(
                getSubsystemKey() + "Pickup/KP",
                CONSTANTS.Vel_KP,
                (val) -> { CONSTANTS.Vel_KP = val; setGains(); });

        DogLog.tunable(
                getSubsystemKey() + "Pickup/KI",
                CONSTANTS.Vel_KI,
                (val) -> { CONSTANTS.Vel_KI = val; setGains(); });

        DogLog.tunable(
                getSubsystemKey() + "Pickup/KD",
                CONSTANTS.Vel_KD,
                (val) -> { CONSTANTS.Vel_KD = val; setGains(); });

        DogLog.tunable(
                getSubsystemKey() + "Pickup/KA",
                CONSTANTS.Vel_KA,
                (val) -> { CONSTANTS.Vel_KA = val; setGains(); });

        // Manual setpoint exposed to AdvantageScope (telemetry/tuning)
        DogLog.tunable(
                getSubsystemKey() + "Pickup/Setpoint",
                teleopSetpoint,
                (val) -> {
                    teleopSetpoint = val;
                    if (useSetpoint) {
                        setTargetVelocity(teleopSetpoint);
                    }
                });

        DogLog.tunable(
                getSubsystemKey() + "Pickup/UseSetpoint",
                useSetpoint ? 1.0 : 0.0,
                (val) -> {
                    useSetpoint = val != 0.0;
                    if (useSetpoint) {
                        setTargetVelocity(teleopSetpoint);
                    } else {
                        // restore behavior based on current state
                        reset();
                    }
                });

        DogLog.tunable(
                getSubsystemKey() + "Pickup/KD",
                CONSTANTS.Vel_KD,
                (val) -> CONSTANTS.Vel_KD = val);
    }

    public void handleStateTransitions(PickupStates wanted) {
        system_state_ = wanted;
    }

    @Override
    public void updateLogic(double timestamp) {
        // if manual setpoint is enabled use it directly
        if (useSetpoint) {
            setTargetVelocity(teleopSetpoint);
            TargetVelocity = teleopSetpoint;
        } else {
            switch (system_state_) {
                default:
                case IDLE:
                    setTargetDutyCycle(CONSTANTS.IDLE_DC);
                    TargetVelocity = 0.0;
                    break;
                case PICKUP:
                    setTargetVelocity(CONSTANTS.PICKUP_SPEED);
                    TargetVelocity = CONSTANTS.PICKUP_SPEED;
                    break;
                case REVERSE:
                    setTargetVelocity(CONSTANTS.REVERSE_SPEED);
                    TargetVelocity = CONSTANTS.REVERSE_SPEED;
                    break;
                case PROFILE:
                break;
            }
        }

        // read current velocity from the motor encoder if available, fallback to pickupSensor
        double currentVelocity = 0.0;
        if (pickupMotor != null) {
            try {
                currentVelocity = pickupMotor.getEncoder().getVelocity();
            } catch (Exception e) {
                currentVelocity = pickupSensor != null ? pickupSensor.getVelocity() : 0.0;
            }
        } else if (pickupSensor != null) {
            currentVelocity = pickupSensor.getVelocity();
        }

        DogLog.log(getSubsystemKey() + "/Pickup/State", system_state_ == null ? "null" : system_state_.name());
        DogLog.log(getSubsystemKey() + "/Pickup/Velocity", currentVelocity);
        DogLog.log(getSubsystemKey() + "/Pickup/TargetVelocity", TargetVelocity);
        DogLog.log(getSubsystemKey() + "/Pickup/ControlOutput", pickupMotor.getAppliedOutput());
        DogLog.log(getSubsystemKey() + "/Pickup/ControlMotorCurrent", pickupMotor.getOutputCurrent());
        DogLog.log(getSubsystemKey() + "/Pickup/ControlType", pickupControl.getControlType());
        DogLog.log(getSubsystemKey() + "/Pickup/MotorTemperature", pickupMotor.getMotorTemperature());
    }

    public void setTargetDutyCycle(double DC) {
        pickupControl.setSetpoint(DC, ControlType.kDutyCycle);
    }

    public void setTargetVelocity(double vel) {
        pickupControl.setSetpoint(vel, ControlType.kVelocity);
    }

    @Override
    public List<SubsystemIoBase> getIos() {
        return Arrays.asList();
    }

    @Override
    public void reset() {
        system_state_ = PickupStates.IDLE;
        pickupControl.setSetpoint(CONSTANTS.IDLE_DC, ControlType.kDutyCycle);
    }



    public void setGains() {
        pickupConfig.closedLoop
                .p(CONSTANTS.Vel_KP, ClosedLoopSlot.kSlot1)
                .i(CONSTANTS.Vel_KI, ClosedLoopSlot.kSlot1)
                .d(CONSTANTS.Vel_KD, ClosedLoopSlot.kSlot1).feedForward
                .kS(CONSTANTS.Vel_KS, ClosedLoopSlot.kSlot1)
                .kV(CONSTANTS.Vel_KV, ClosedLoopSlot.kSlot1)
                .kA(CONSTANTS.Vel_KA, ClosedLoopSlot.kSlot1);

        pickupMotor.configure(
                pickupConfig, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
    }
}
