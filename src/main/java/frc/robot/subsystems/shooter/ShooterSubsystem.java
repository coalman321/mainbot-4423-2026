package frc.robot.subsystems.shooter;

import com.marswars.mechanisms.FlywheelMech;
import com.marswars.mechanisms.RollerMech;
import com.marswars.subsystem.MwSubsystem;
import com.marswars.subsystem.SubsystemIoBase;

import dev.doglog.DogLog;
import frc.robot.subsystems.shooter.ShooterConstants.ShooterStates;
import java.util.Arrays;
import java.util.List;

public class ShooterSubsystem extends MwSubsystem<ShooterStates, ShooterConstants> {
    private static ShooterSubsystem instance_ = null;

    public static ShooterSubsystem getInstance() {
        if (instance_ == null) {
            instance_ = new ShooterSubsystem();
        }
        return instance_;
    }

    private RollerMech indexer_;
    private FlywheelMech flywheel_;

    public ShooterSubsystem() {
        super(ShooterStates.IDLE, new ShooterConstants());
        indexer_ =new RollerMech(getSubsystemKey(), List.of(CONSTANTS.INDEX_MOTOR_CONFIG), CONSTANTS.INDEXER_GEAR_RATIO);
        flywheel_ = new FlywheelMech(getSubsystemKey(),
        List.of(CONSTANTS.SHOOTER_MOTOR_CONFIG),
        CONSTANTS.SHOOTER_GEAR_RATIO,                
        CONSTANTS.SHOOTER_WHEEL_INERTIA,
        CONSTANTS.SHOOTER_WHEEL_RADIUS_METERS);
    }

    // @Override
    // public void handleStateTransition(ShooterStates wanted) {
    // }

    @Override
    public void updateLogic(double timestamp) {
        switch (system_state_) {
            case IDLE:

                break;
            case READY:

                break;
            case SPIN_UP:

                break;
            case SHOOT:

                break;
        }
        // Log Data
        DogLog.log(getSubsystemKey() + "/State", system_state_.toString());
    }

    @Override
    public List<SubsystemIoBase> getIos() {
        return Arrays.asList(indexer_, flywheel_);
    }

    @Override
    public void reset() {
        system_state_ = ShooterStates.IDLE;
    }
}
