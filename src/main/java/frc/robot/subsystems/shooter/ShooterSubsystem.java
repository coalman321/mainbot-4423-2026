package frc.robot.subsystems.shooter;

import com.marswars.geometry.LaunchTrajectory;
import com.marswars.geometry.LaunchTrajectory.TrajectorySol;
import com.marswars.mechanisms.FlywheelMech;
import com.marswars.mechanisms.RollerMech;
import com.marswars.subsystem.MwSubsystem;
import com.marswars.subsystem.SubsystemIoBase;
import com.marswars.util.TunablePid;

import frc.robot.subsystems.localization.LocalizationSubsystem;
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
    private LaunchTrajectory trajectory;
    private double shootingSpeed = 0.0;

    public ShooterSubsystem() {
        super(ShooterStates.IDLE, new ShooterConstants());
        indexer_ =
                new RollerMech(
                        getSubsystemKey(),
                        List.of(CONSTANTS.INDEX_MOTOR_CONFIG),
                        CONSTANTS.INDEXER_GEAR_RATIO);
        flywheel_ =
                new FlywheelMech(
                        getSubsystemKey(),
                        List.of(CONSTANTS.SHOOTER_MOTOR_CONFIG),
                        CONSTANTS.SHOOTER_GEAR_RATIO,
                        CONSTANTS.SHOOTER_WHEEL_INERTIA,
                        CONSTANTS.SHOOTER_WHEEL_RADIUS_METERS);
        trajectory =
                new LaunchTrajectory(
                        CONSTANTS.HUB, CONSTANTS.LAUNCH_HIEGHT, CONSTANTS.LAUNCH_ANGLE);
        trajectory.addVelocityPoint(3, 5);



        flywheel_.TunablePid(getSubsystemKey(), this::configVelocitySlot, CONSTANTS.SHOOTER_VELOCITY_GAINS);
        //TunablePid.create(getSubsystemKey(), this::configVelocitySlot, CONSTANTS.SHOOTER_VELOCITY_GAINS);
        
    }

    // @Override
    // public void handleStateTransition(ShooterStates wanted) {
    // }

    @Override
    public void updateLogic(double timestamp) {

        TrajectorySol solution =
                trajectory.getSolution(LocalizationSubsystem.getInstance().getFieldPose());

        switch (system_state_) {
            case IDLE:
                indexer_.setTargetDutyCycle(0);
                flywheel_.setTargetDutyCycle(0);
                break;
            case REDUCED_SPEED:
                indexer_.setTargetDutyCycle(0);
                flywheel_.setTargetDutyCycle(CONSTANTS.SHOOT_DUTY_CYCLE_REDUCED);
                break;
            case SPIN_UP:
                indexer_.setTargetDutyCycle(0);
                flywheel_.setTargetVelocity(shootingSpeed);
                break;
            case PASSING:
                indexer_.setTargetDutyCycle(CONSTANTS.INDEXER_DUTY_CYCLE);
                flywheel_.setTargetVelocity(shootingSpeed);
                break;
            case SCORING:
                flywheel_.setTargetVelocity(shootingSpeed);
                indexer_.setTargetDutyCycle(CONSTANTS.INDEXER_DUTY_CYCLE);
                break;
            case TUNING:
                flywheel_.setTargetVelocity(shootingSpeed);
                indexer_.setTargetDutyCycle(0);
                break;
        }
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
