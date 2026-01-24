package frc.robot.subsystems.shooter;

import com.marswars.geometry.LaunchTrajectory;
import com.marswars.geometry.LaunchTrajectory.TrajectorySol;
import com.marswars.mechanisms.FlywheelMech;
import com.marswars.mechanisms.RollerMech;
import com.marswars.subsystem.MwSubsystem;
import com.marswars.subsystem.SubsystemIoBase;
import dev.doglog.DogLog;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.util.Units;
import frc.robot.subsystems.localization.LocalizationSubsystem;
import frc.robot.subsystems.shooter.ShooterConstants.ShooterStates;
import frc.robot.subsystems.swerve.SwerveSubsystem;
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
    private double headingAngle = 0.0;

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
    }

    // @Override
    // public void handleStateTransition(ShooterStates wanted) {
    // }

    @Override
    public void updateLogic(double timestamp) {

        TrajectorySol solution =
                trajectory.getSolution(LocalizationSubsystem.getInstance().getFieldPose());
        headingAngle = solution.heading_angle;
        SwerveSubsystem.getInstance()
                .setDesiredRotationLock(Rotation2d.fromRadians(headingAngle));

        if (solution.valid) {
            shootingSpeed =
                    solution.velocity
                            / CONSTANTS.SHOOTER_WHEEL_RADIUS_METERS
                            * CONSTANTS.TRACTION_EFF_SHOOTER;
            headingAngle = solution.heading_angle;
        }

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
            case DUMP:
                flywheel_.setTargetVelocity(shootingSpeed);
                indexer_.setTargetDutyCycle(CONSTANTS.INDEXER_DUTY_CYCLE_DUMP);
                break;
            case PROFILE:
                break; // does nothing
        }
        DogLog.log(getSubsystemKey() + "TrajectorySolver/Valid", solution.valid);
        DogLog.log(
                getSubsystemKey() + "TrajectorySolver/LaunchAngle",
                Units.radiansToDegrees(solution.exit_angle));
        DogLog.log(
                getSubsystemKey() + "TrajectorySolver/LaunchHeading",
                Units.radiansToDegrees(solution.heading_angle));
        DogLog.log(getSubsystemKey() + "TrajectorySolver/LaunchVelocity", solution.velocity);
        DogLog.log(
                getSubsystemKey() + "TrajectorySolver/Path",
                trajectory.getTrajectoryVisualization(
                        solution, LocalizationSubsystem.getInstance().getFieldPose()));
    }


    public void adjustAngle(double adjustment){
        headingAngle = adjustment + headingAngle;
    }

    public void adjustSpeed(double adjustment){
        shootingSpeed= shootingSpeed + adjustment;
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
