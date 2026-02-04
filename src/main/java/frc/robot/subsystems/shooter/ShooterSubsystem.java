package frc.robot.subsystems.shooter;

import com.marswars.geometry.LaunchTrajectory;
import com.marswars.geometry.LaunchTrajectory.TrajectorySol;
import com.marswars.mechanisms.FlywheelMech;
import com.marswars.mechanisms.RollerMech;
import com.marswars.subsystem.MwSubsystem;
import com.marswars.subsystem.SubsystemIoBase;
import dev.doglog.DogLog;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.util.Units;
import frc.robot.lib2026.FieldRegions;
import frc.robot.subsystems.localization.LocalizationSubsystem;
import frc.robot.subsystems.shooter.ShooterConstants.ShooterStates;
import frc.robot.subsystems.swerve.SwerveConstants.SwerveStates;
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
    private double headingAngleTotalAdj = 0.0;
    private double shootingSpeedTotalAdj = 0.0;
    private boolean autoShoot = false;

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
                        List.of(
                                CONSTANTS.SHOOTER_MOTOR_CONFIG,
                                CONSTANTS.SHOOTER_MOTOR_CONFIG_FOLLOWER),
                        CONSTANTS.SHOOTER_GEAR_RATIO,
                        CONSTANTS.SHOOTER_WHEEL_INERTIA,
                        CONSTANTS.SHOOTER_WHEEL_RADIUS_METERS);
        trajectory =
                new LaunchTrajectory(
                        CONSTANTS.HUB, CONSTANTS.LAUNCH_HEIGHT, CONSTANTS.LAUNCH_ANGLE);
        trajectory.addVelocityPoint(3, 5);
    }

    @Override
    public void handleStateTransition(ShooterStates wanted) {
       Pose2d current_pose = LocalizationSubsystem.getInstance().getFieldPose();
        //if (wanted == ShooterStates.SHOOT && flywheel_.getCurrentVelocity() <= 200 ) { //shootingSpeed - CONSTANTS.SHOOTING_SPEED_MINIMUM_VELOCITY
       //     system_state_ = ShooterStates.SPIN_UP;
        if (wanted == ShooterStates.SHOOT && autoShoot == true && FieldRegions.LEFT_PASS_REGION.contains(current_pose)) { 
            system_state_ = ShooterStates.PASSING;
        }else if(wanted == ShooterStates.SHOOT && autoShoot == true && FieldRegions.RIGHT_PASS_REGION.contains(current_pose)){
            system_state_ = ShooterStates.PASSING;
        }else if (wanted == ShooterStates.SHOOT && autoShoot == true && FieldRegions.ALLIANCE_ZONE.contains(current_pose)) { 
            system_state_ = ShooterStates.SCORING;
        }else{
            system_state_ = ShooterStates.SHOOT;
        }
        system_state_ = wanted;


    } 

    @Override
    public void updateLogic(double timestamp) {
        Pose2d current_pose = LocalizationSubsystem.getInstance().getFieldPose();
        if(FieldRegions.LEFT_PASS_REGION.contains(current_pose)){
            trajectory.setTarget(CONSTANTS.LEFT_PASS);
        }else if(FieldRegions.RIGHT_PASS_REGION.contains(current_pose)){
            trajectory.setTarget(CONSTANTS.RIGHT_PASS);
        }else if(FieldRegions.ALLIANCE_ZONE.contains(current_pose)){
            trajectory.setTarget(CONSTANTS.HUB);
        }
        TrajectorySol solution =
                trajectory.getSolution(current_pose);
        headingAngle = solution.heading_angle;

        if (solution.valid) {
            shootingSpeed =
                    solution.velocity
                            * 2.0
                            / CONSTANTS.SHOOTER_WHEEL_RADIUS_METERS
                            / CONSTANTS.TRACTION_EFF_SHOOTER;
            headingAngle = solution.heading_angle;
        }
        SwerveSubsystem.getInstance()
                .setDesiredRotationLock(
                        Rotation2d.fromRadians(headingAngle + headingAngleTotalAdj));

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
                flywheel_.setTargetVelocity(shootingSpeed + shootingSpeedTotalAdj);
                break;
            case PASSING:
                indexer_.setTargetDutyCycle(CONSTANTS.INDEXER_DUTY_CYCLE);
                flywheel_.setTargetVelocity(shootingSpeed + shootingSpeedTotalAdj);
                SwerveSubsystem.getInstance().setWantedState(SwerveStates.ROTATION_LOCK);
                break;
            case SCORING:
                flywheel_.setTargetVelocity(shootingSpeed + shootingSpeedTotalAdj);
                indexer_.setTargetDutyCycle(CONSTANTS.INDEXER_DUTY_CYCLE);
                SwerveSubsystem.getInstance().setWantedState(SwerveStates.ROTATION_LOCK);
                break;
            case SHOOT:
                flywheel_.setTargetVelocity(shootingSpeed + shootingSpeedTotalAdj);
                indexer_.setTargetDutyCycle(CONSTANTS.INDEXER_DUTY_CYCLE);
            case DUMP:
                flywheel_.setTargetVelocity(shootingSpeed + shootingSpeedTotalAdj);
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
        DogLog.log(getSubsystemKey() + "test", autoShoot);
        
    }

    public void adjustAnglePos() {
        headingAngleTotalAdj = headingAngleTotalAdj + CONSTANTS.SHOOTER_ADJUSTMENTS_ANGLE;
        if (headingAngleTotalAdj > CONSTANTS.SHOOTER_ADJUSTMENTS_ANGLE_MAX) {
            headingAngleTotalAdj = CONSTANTS.SHOOTER_ADJUSTMENTS_ANGLE_MAX;
        }
    }

    public void adjustAngleNeg() {
        headingAngleTotalAdj = headingAngleTotalAdj - CONSTANTS.SHOOTER_ADJUSTMENTS_ANGLE;
        if (headingAngleTotalAdj < -CONSTANTS.SHOOTER_ADJUSTMENTS_ANGLE_MAX) {
            headingAngleTotalAdj = -CONSTANTS.SHOOTER_ADJUSTMENTS_ANGLE_MAX;
        }
    }

    public void adjustSpeedPos() {
        shootingSpeedTotalAdj = shootingSpeedTotalAdj + CONSTANTS.SHOOTER_ADJUSTMENTS_SPEED;
        if (shootingSpeedTotalAdj > CONSTANTS.SHOOTER_ADJUSTMENTS_SPEED_MAX) {
            shootingSpeedTotalAdj = CONSTANTS.SHOOTER_ADJUSTMENTS_SPEED_MAX;
        }
    }

    public void adjustSpeedNeg() {
        shootingSpeedTotalAdj = shootingSpeedTotalAdj + CONSTANTS.SHOOTER_ADJUSTMENTS_SPEED;
        if (shootingSpeedTotalAdj < -CONSTANTS.SHOOTER_ADJUSTMENTS_SPEED_MAX) {
            shootingSpeedTotalAdj = -CONSTANTS.SHOOTER_ADJUSTMENTS_SPEED_MAX;
        }
    }

    public void setAutoShoot() {
        autoShoot = true;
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
