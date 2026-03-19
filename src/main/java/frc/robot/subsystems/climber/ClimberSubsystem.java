package frc.robot.subsystems.climber;

import com.marswars.mechanisms.ArmMech;
import com.marswars.subsystem.MwSubsystem;
import com.marswars.subsystem.SubsystemIoBase;
import dev.doglog.DogLog;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.subsystems.Jiggler.JigglerConstants.JigglerStates;
import frc.robot.subsystems.Jiggler.JigglerSubsystem;
import frc.robot.subsystems.Pickup.PickupConstants.PickupStates;
import frc.robot.subsystems.Pickup.PickupSubsystem;
import frc.robot.subsystems.climber.ClimberConstants.ClimberStates;
import frc.robot.subsystems.shooter.ShooterConstants.ShooterStates;
import frc.robot.subsystems.shooter.ShooterSubsystem;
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

    private final ArmMech climber_mech_;

    private double feed_forward = 0.0;

    private ClimberSubsystem() {
        super(ClimberStates.IDLE, new ClimberConstants());

        climber_mech_ =
                new ArmMech(
                        getSubsystemKey(),
                        List.of(CONSTANTS.CLIMBER_MOTOR_CONFIG),
                        CONSTANTS.CLIMBER_GEAR_RATIO,
                        CONSTANTS.ARM_LENGTH_METERS,
                        CONSTANTS.ARM_MASS_KG,
                        CONSTANTS.MIN_ANGLE_RAD,
                        CONSTANTS.MAX_ANGLE_RAD);

        DogLog.tunable(
                getSubsystemKey() + "Climber/FeedForward",
                CONSTANTS.CLIMBER_VOLTAGE_FF,
                (val) -> feed_forward = val);
    }

    // ============================================================
    // STATE TRANSITIONS
    // ============================================================

    @Override
    public void handleStateTransition(ClimberStates wanted) {
        switch (wanted) {
            case READY:
                if (isClimberReady() == false) {
                    system_state_ = ClimberStates.READY;
                } else if (isClimberReady()) {
                    system_state_ = ClimberStates.IDLE;
                }
                break;

            case CLIMBING_UP:
                if (isClimberReady() || system_state_ == ClimberStates.CLIMBING_UP) {
                    system_state_ = ClimberStates.CLIMBING_UP;
                } else {
                    system_state_ = ClimberStates.READY;
                }
                break;

            case STOWED:
                if (isClimberStowed() == false) {
                    system_state_ = ClimberStates.STOWED;
                } else if (isClimberStowed()) {
                    system_state_ = ClimberStates.IDLE;
                }

                break;

            case ADJUST_POS:
                if (system_state_ != ClimberStates.CLIMBING_UP) {
                    system_state_ = ClimberStates.ADJUST_POS;
                }
                break;

            case ADJUST_NEG:
                if (system_state_ != ClimberStates.CLIMBING_UP) {
                    system_state_ = ClimberStates.ADJUST_NEG;
                }
                break;

            case PROFILE:
                system_state_ = ClimberStates.PROFILE;
                break;

            case IDLE:
            default:
                if (system_state_ != ClimberStates.CLIMBING_UP) {
                    system_state_ = ClimberStates.IDLE;
                }
                break;
        }
    }

    // ============================================================
    // LOGIC LOOP
    // ============================================================

    @Override
    public void updateLogic(double timestamp) {

        switch (system_state_) {
            case READY:
                climber_mech_.setTargetPosition(CONSTANTS.READY_TARGET_ANGLE_RAD);
                break;

            case CLIMBING_UP:
                // climber_mech_.setTargetPosition(CONSTANTS.CLIMB_TARGET_ANGLE_RAD);

                climber_mech_.setTargetPositionWithFF(
                        CONSTANTS.CLIMB_TARGET_ANGLE_RAD, feed_forward);
                cancelSubsystemOutput();
                break;

            case STOWED:
                climber_mech_.setTargetPosition(CONSTANTS.STOWED_ANGLE_RAD);
                break;

            case ADJUST_POS:
                climber_mech_.setTargetDutyCycle(CONSTANTS.CLIMBER_ADJUST_POS_DC);
                break;

            case ADJUST_NEG:
                climber_mech_.setTargetDutyCycle(CONSTANTS.CLIMBER_ADJUST_NEG_DC);
                break;

            case PROFILE:
                // External command controls target
                break;

            case IDLE:
            default:
                climber_mech_.setTargetDutyCycle(0.0);
                break;
        }
    }

    // ============================================================
    // UTILITIES
    // ============================================================

    @Override
    public void reset() {
        system_state_ = ClimberStates.IDLE;
    }

    @Override
    public List<SubsystemIoBase> getIos() {
        return Arrays.asList(climber_mech_);
    }

    /**
     * Checks if the climber is in position to start climbing (i.e. at the ready position)
     *
     * @return true if the climber is at the ready position, false otherwise
     */
    public boolean isClimberReady() {
        return MathUtil.isNear(
                CONSTANTS.READY_TARGET_ANGLE_RAD,
                climber_mech_.getCurrentPosition(),
                CONSTANTS.READY_TOLERANCE_RAD);
    }

    /**
     * Checks if the climber is at the climb target position
     *
     * @return true if the climber is at the climb target position, false otherwise
     */
    public boolean atClimbTarget() {
        return MathUtil.isNear(
                CONSTANTS.CLIMB_TARGET_ANGLE_RAD,
                climber_mech_.getCurrentPosition(),
                CONSTANTS.CLIMB_TOLERANCE_RAD);
    }

    /**
     * Cancels other subsystems' outputs if the climber is climbing up, to prevent other motors from
     * applying torque to the climber and causing instability
     */
    public void cancelSubsystemOutput() {
        if (system_state_ == ClimberStates.CLIMBING_UP) {
            ShooterSubsystem.getInstance().setWantedState(ShooterStates.IDLE);
            PickupSubsystem.getInstance().setWantedState(PickupStates.IDLE);
            JigglerSubsystem.getInstance().setWantedState(JigglerStates.IDLE);
        }
    }

    /**
     * Zeros the climber angle by setting the current position of the climber mech to 0
     *
     * @return a command that zeros the climber angle
     */
    public Command zeroClimberAngle() {
        return Commands.runOnce(() -> climber_mech_.setCurrentPosition(0.0));
    }

    /**
     * Checks if climber is stowed
     *
     * @return true if the climber is in the stowed position, false otherwise
     */
    public boolean isClimberStowed() {
        return MathUtil.isNear(
                CONSTANTS.STOWED_ANGLE_RAD,
                climber_mech_.getCurrentPosition(),
                CONSTANTS.STOW_TOLERANCE_RAD);
    }
}
