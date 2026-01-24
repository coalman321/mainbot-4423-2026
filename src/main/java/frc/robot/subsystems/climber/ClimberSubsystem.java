package frc.robot.subsystems.climber;

import com.marswars.mechanisms.ElevatorMech;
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
      case CLIMBING_UP:
      case CLIMBING_DOWN:
      case IDLE:
        // All transitions are always allowed
        system_state_ = wanted;
        break;

      default:
        break;
    }
  }

  @Override
  public void updateLogic(double timestamp) {
    switch (system_state_) {
      case CLIMBING_UP:
        // Go to climb height AND hold it there with PID
        climber_mech_.setTargetPosition(CONSTANTS.CLIMB_TARGET_HEIGHT_METERS);
        break;

      case CLIMBING_DOWN:
        climber_mech_.setTargetPosition(0.0);
        break;

      case IDLE:
      default:
        climber_mech_.setTargetDutyCycle(0.0);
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

  private boolean isAtClimbHeight() {
    return Math.abs(
        climber_mech_.getCurrentPosition() - CONSTANTS.CLIMB_TARGET_HEIGHT_METERS) <= CONSTANTS.CLIMB_TOLERANCE_METERS;
  }
}
