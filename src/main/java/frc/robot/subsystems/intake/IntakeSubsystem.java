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

    // @Override
    // public void handleStateTransition(ShooterStates wanted) {
    // }

    @Override
    public void updateLogic(double timestamp) {
        switch (system_state_) {
            case DEPLOY:
                Arm_.setTargetPosition(CONSTANTS.ARM_PICKUP_POSITION);
                Roller_.setTargetDutyCycle(CONSTANTS.INTAKE_DUTY_CYCLE);
                break;
            case RETRACT:
                Arm_.setTargetPosition(CONSTANTS.ARM_RETRACT_POSITION);
                Roller_.setTargetDutyCycle(0);
                break;
            default:
            case IDLE:
                Arm_.setTargetDutyCycle(0);
                Roller_.setTargetDutyCycle(0);
                break;
            case PICKUP:
                Roller_.setTargetDutyCycle(CONSTANTS.INTAKE_DUTY_CYCLE);
                Arm_.setTargetPosition(CONSTANTS.ARM_PICKUP_POSITION);
                break;
            case REVERSE:
                Roller_.setTargetDutyCycle(-CONSTANTS.INTAKE_DUTY_CYCLE);
                Arm_.setTargetPosition(CONSTANTS.ARM_PICKUP_POSITION);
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

    public void detectHardStopReatract() {
        Arm_.setTargetVelocity(0.2);
        if (Arm_.getCurrentVelocity() > 0.5) {
            Arm_.setTargetDutyCycle(-CONSTANTS.ARM_DUTY_CYCLE);
        } else {
            Arm_.setTargetVelocity(0);
        }
    }

    public void detectHardStopDeploy() {
        if (Arm_.getCurrentVelocity() > 0.5) {
            Arm_.setTargetDutyCycle(CONSTANTS.ARM_DUTY_CYCLE);
        } else {
            Arm_.setTargetVelocity(0);
        }
    }
}
