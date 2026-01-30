package frc.robot.subsystems.climber;

import com.marswars.mechanisms.ElevatorMech;
import com.marswars.subsystem.MwSubsystem;
import com.marswars.subsystem.SubsystemIoBase;
import frc.robot.subsystems.climber.ClimberConstants.ClimberStates;
import frc.robot.subsystems.intake.IntakeSubsystem;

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

    private ElevatorMech climber_mech_;

    public ClimberSubsystem() {
        super(ClimberStates.IDLE, new ClimberConstants());

        climber_mech_ = new ElevatorMech(
                getSubsystemKey(),
                List.of(CONSTANTS.CLIMBER_MOTOR_CONFIG),
                CONSTANTS.CLIMBER_GEAR_RATIO,
                CONSTANTS.DRUM_RADIUS_METERS,
                CONSTANTS.CARRIAGE_MASSS_KG,
                CONSTANTS.MAX_EXTENSION,
                CONSTANTS.RIGGING_RATIO);
    }

    @Override
    public void handleStateTransition(ClimberStates wanted) {
        switch (wanted) {

            case EXTENDING:
                if (system_state_ == ClimberStates.IDLE) {
                    system_state_ = ClimberStates.EXTENDING;
                }
                break;

            case CLIMBING_UP:
                if (system_state_ == ClimberStates.EXTENDING && isFullyExtended()) {
                    system_state_ = ClimberStates.CLIMBING_UP;
                }
                break;

            case CLIMBING_DOWN:
                if (system_state_ == ClimberStates.CLIMBING_UP) {
                    system_state_ = ClimberStates.CLIMBING_DOWN;
                }
                break;

            case RETRACTING:
                if (system_state_ == ClimberStates.CLIMBING_DOWN && isAtHangHeight()) {
                    system_state_ = ClimberStates.RETRACTING;
                }
                break;

            case IDLE:
                system_state_ = ClimberStates.IDLE;
                break;

            default:
                break;
        }
    }

    @Override
    public void updateLogic(double timestamp) {
        switch (system_state_) {

            case EXTENDING:
                climber_mech_.setTargetPosition(CONSTANTS.MAX_EXTENSION);
                break;

            case CLIMBING_UP:
                climber_mech_.setTargetPosition(CONSTANTS.CLIMB_TARGET_HEIGHT_METERS);
                break;

            case CLIMBING_DOWN:
                climber_mech_.setTargetPosition(CONSTANTS.MAX_EXTENSION);
                break;

            case RETRACTING:
                climber_mech_.setTargetPosition(0.0);
                break;

            case IDLE:
            default:
                climber_mech_.setTargetDutyCycle(0.0);
                break;
        }

        autoAdvanceStates();
    }

    private void autoAdvanceStates() {
        switch (system_state_) {

            case EXTENDING:
                // Guarded auto-advance:
                // only climb if climber is ready AND intake is safely stowed
                if (isFullyExtended()
                        && IntakeSubsystem.getInstance().isStowed()) {
                    system_state_ = ClimberStates.CLIMBING_UP;
                }
                break;

            case CLIMBING_DOWN:
                if (isAtHangHeight()) {
                    system_state_ = ClimberStates.RETRACTING;
                }
                break;

            case RETRACTING:
                if (isFullyRetracted()) {
                    system_state_ = ClimberStates.IDLE;
                }
                break;

            default:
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

    // Helper Functions

    private boolean isFullyExtended() {
        return Math.abs(
                climber_mech_.getCurrentPosition() - CONSTANTS.MAX_EXTENSION) <= CONSTANTS.EXTENSION_TOLERANCE_METERS;
    }

    private boolean isAtHangHeight() {
        return Math.abs(
                climber_mech_.getCurrentPosition() - CONSTANTS.MAX_EXTENSION) <= CONSTANTS.HANG_TOLERANCE_METERS;
    }

    private boolean isFullyRetracted() {
        return climber_mech_.getCurrentPosition() <= CONSTANTS.RETRACT_TOLERANCE_METERS;
    }

    private boolean isAtClimbHeight() {
        return Math.abs(climber_mech_.getCurrentPosition()
                - CONSTANTS.CLIMB_TARGET_HEIGHT_METERS) <= CONSTANTS.CLIMB_TOLERANCE_METERS;
    }
}
