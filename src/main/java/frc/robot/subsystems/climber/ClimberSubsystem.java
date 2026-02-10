package frc.robot.subsystems.climber;

import com.marswars.mechanisms.ArmMech;
import com.marswars.subsystem.MwSubsystem;
import com.marswars.subsystem.SubsystemIoBase;

import frc.robot.subsystems.climber.ClimberConstants.ClimberStates;

import java.util.Arrays;
import java.util.List;

public class ClimberSubsystem extends MwSubsystem<ClimberStates, ClimberConstants> {

    private static ClimberSubsystem instance_ = null;

    public static ClimberSubsystem getInstance() {
        if (instance_ == null) {
            instance_ = new ClimberSubsystem();
        }
        return instance_;
    }

    private ArmMech climber_mech_;

    public ClimberSubsystem() {
        super(ClimberStates.IDLE, new ClimberConstants());

        climber_mech_ = new ArmMech(
                getSubsystemKey(),
                List.of(CONSTANTS.CLIMBER_MOTOR_CONFIG),
                CONSTANTS.CLIMBER_GEAR_RATIO,
                CONSTANTS.ARM_LENGTH_METERS,
                CONSTANTS.ARM_MASS_KG,
                CONSTANTS.MIN_ANGLE_RAD,
                CONSTANTS.MAX_ANGLE_RAD);
    }

    @Override
    public void handleStateTransition(ClimberStates wanted) {
        switch (wanted) {
            case READY:
                system_state_ = ClimberStates.READY;
                break;

            case CLIMBING_UP:
                // SAFETY CHECK
                if (isClimberReady()) {
                    system_state_ = ClimberStates.CLIMBING_UP;
                } else {
                    // Force deploy if not ready
                    system_state_ = ClimberStates.READY;
                }
                break;

            case IDLE:
                system_state_ = ClimberStates.IDLE;
                break;

            case PROFILE:
                system_state_ = ClimberStates.PROFILE;
                break;

            default:
                break;
        }
    }

    @Override
    public void updateLogic(double timestamp) {
        switch (system_state_) {

            case READY:
                climber_mech_.setTargetPosition(CONSTANTS.READY_TARGET_ANGLE_RAD);
                break;

            case CLIMBING_UP:
                climber_mech_.setTargetPosition(CONSTANTS.CLIMB_TARGET_ANGLE_RAD);
                break;

            case IDLE:
            default:
                climber_mech_.setTargetPosition(CONSTANTS.STOWED_ANGLE_RAD);
                break;

            case PROFILE:
                // does nothing on purpose
                break;
        }
    }

    @Override
    public void reset() {
        system_state_ = ClimberStates.IDLE;
    }

    @Override
    public List<SubsystemIoBase> getIos() {
        return Arrays.asList(climber_mech_);
    }

    public boolean isClimberReady() {
        // return MathUtil.isNear(CONSTANTS.DEPLOY_TARGET_ANGLE_RAD,
        // climber_mech_.getCurrentPosition(), CONSTANTS.DEPLOY_TOLERANCE_RAD); orginal
        return -CONSTANTS.READY_TOLERANCE_RAD < climber_mech_.getCurrentPosition();
    }
}
