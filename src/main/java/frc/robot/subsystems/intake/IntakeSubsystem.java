package frc.robot.subsystems.intake;

import com.marswars.mechanisms.ArmMech;
import com.marswars.mechanisms.RollerMech;
import com.marswars.subsystem.MwSubsystem;
import com.marswars.subsystem.SubsystemIoBase;
import frc.robot.subsystems.intake.IntakeConstants.IntakeStates;
import java.util.Arrays;
import java.util.List;

public class IntakeSubsystem extends MwSubsystem<IntakeStates, IntakeConstants> {
    private static IntakeSubsystem instance_ = null;

    public static IntakeSubsystem getInstance() {
        if (instance_ == null) {
            instance_ = new IntakeSubsystem();
        }
        return instance_;
    }

    public ArmMech Arm_;
    public RollerMech Roller_;

    // log data

    public IntakeSubsystem() {
        super(IntakeStates.IDLE, new IntakeConstants());
        Roller_ =
                new RollerMech(
                        CONSTANTS.INTAKE_LOGGING_PREFIX,
                        List.of(CONSTANTS.INTAKE_MOTOR_CONFIG),
                        CONSTANTS.INTAKE_GEAR_RATIO);

        Arm_ =
                new ArmMech(
                        CONSTANTS.ARM_LOGGING_PREFIX,
                        List.of(CONSTANTS.ARM_MOTOR_CONFIG),
                        CONSTANTS.ARM_GEAR_RATIO,
                        CONSTANTS.ARM_LENGTH,
                        CONSTANTS.ARM_MASS,
                        CONSTANTS.ARM_MIN_ANGLE,
                        CONSTANTS.ARM_MAX_ANGLE);
    }

    public void handleStateTransitions(IntakeStates wanted) {
        if (wanted == IntakeStates.PICKUP && system_state_ == IntakeStates.DEPLOYED) {
            system_state_ = wanted;
        } else {
            system_state_ = IntakeStates.DEPLOY;
        }

        if (wanted == IntakeStates.IDLE && system_state_ == IntakeStates.RETRACTED) {
            system_state_ = wanted;
        } else {
            system_state_ = IntakeStates.RETRACT;
        }

        if (wanted == IntakeStates.RETRACTED && system_state_ == IntakeStates.IDLE) {
            system_state_ = wanted;
        } else if (wanted == IntakeStates.RETRACTED && system_state_ == IntakeStates.RETRACTED) {
            system_state_ = wanted;
        } else {
            system_state_ = IntakeStates.RETRACT;
        }

        if (wanted == IntakeStates.DEPLOYED && system_state_ == IntakeStates.IDLE) {
            system_state_ = IntakeStates.DEPLOY;
        } else if (wanted == IntakeStates.DEPLOY && system_state_ == IntakeStates.RETRACTED) {
            system_state_ = IntakeStates.DEPLOY;
        } else {
            system_state_ = wanted;
        }

        if (wanted == IntakeStates.REVERSE && system_state_ == IntakeStates.PICKUP) {
            system_state_ = wanted;
        } else if (wanted == IntakeStates.REVERSE && system_state_ == IntakeStates.DEPLOYED) {
            system_state_ = wanted;
        } else {
            system_state_ = IntakeStates.DEPLOYED;
        }
    }

    @Override
    public void updateLogic(double timestamp) {
        switch (system_state_) {
            case DEPLOY:
                detectHardStopDeploy();
                Roller_.setTargetDutyCycle(0);
                break;
            case DEPLOYED:
                Arm_.setTargetDutyCycle(CONSTANTS.ARM_HOLD_DOWN_DUTY_CYCLE);
                break;
            case RETRACT:
                detectHardStopRetract();
                Roller_.setTargetVelocity(0);
                break;
            case RETRACTED:
                Arm_.setTargetDutyCycle(CONSTANTS.ARM_HOLD_UP_DUTY_CYCLE);
            default:
            case IDLE:
                Arm_.setTargetDutyCycle(0);
                Roller_.setTargetVelocity(0);
                break;
            case PICKUP:
                Roller_.setTargetDutyCycle(CONSTANTS.INTAKE_DUTY_CYCLE);
                Arm_.setTargetDutyCycle(CONSTANTS.ARM_HOLD_DOWN_DUTY_CYCLE);
                break;
            case REVERSE:
                Roller_.setTargetDutyCycle(-CONSTANTS.INTAKE_DUTY_CYCLE);
                Arm_.setTargetDutyCycle(CONSTANTS.ARM_HOLD_DOWN_DUTY_CYCLE);
                break;
        }
    }

    @Override
    public List<SubsystemIoBase> getIos() {
        return Arrays.asList(Roller_);
    }

    @Override
    public void reset() {
        system_state_ = IntakeStates.IDLE;
    }

    public double getArmPosition() {
        return Arm_.getCurrentPosition();
    }

    public double getRollerVelocity() {
        return Roller_.getCurrentVelocity();
    }

    public void zeroArmPosition() {
        Arm_.setCurrentPosition(0);
    }

    public void detectHardStopDeploy() {
        Arm_.setTargetDutyCycle(CONSTANTS.ARM_DUTY_CYCLE);
        if (Arm_.getCurrentVelocity() < 0.05) {
            Arm_.setTargetDutyCycle(CONSTANTS.ARM_HOLD_DOWN_DUTY_CYCLE);
        } else {
            Arm_.setTargetDutyCycle(CONSTANTS.ARM_DUTY_CYCLE);
        }
    }

    public void detectHardStopRetract() {
        Arm_.setTargetDutyCycle(-CONSTANTS.ARM_DUTY_CYCLE);
        if (Arm_.getCurrentVelocity() < 0.05) {
            Arm_.setTargetDutyCycle(CONSTANTS.ARM_HOLD_UP_DUTY_CYCLE);
        } else {
            Arm_.setTargetDutyCycle(-CONSTANTS.ARM_DUTY_CYCLE);
        }
    }
}
