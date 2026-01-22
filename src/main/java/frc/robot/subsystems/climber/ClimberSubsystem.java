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

        climber_mech_ =
                new ElevatorMech(
                        getSubsystemKey(),
                        List.of(CONSTANTS.CLIMBER_MOTOR_CONFIG),
                        CONSTANTS.CLIMBER_GEAR_RATIO,
                        CONSTANTS.DRUM_RADIUS_METERS,
                        CONSTANTS.CARRIAGE_MASSS_KG,
                        CONSTANTS.MAX_EXTENSION,
                        CONSTANTS.RIGGING_RATIO);
    }

    @Override
    public List<SubsystemIoBase> getIos() {
        return Arrays.asList(climber_mech_);
    }

    @Override
    public void updateLogic(double timestamp) {
        switch (system_state_) {
            case CLIMBING:
                // Insert climbing code here
                break;
            case IDLE:
            default:
                // Insert idle code here
                break;
        }
    }

    @Override
    public void reset() {}
}
