package frc.robot.subsystems.shooter;

import com.marswars.geometry.AllianceFlipUtil;
import com.marswars.geometry.LaunchTrajectory;
import com.marswars.geometry.LaunchTrajectory.TrajectorySol;
import com.marswars.mechanisms.FlywheelMech;
import com.marswars.mechanisms.RollerMech;
import com.marswars.subsystem.MwSubsystem;
import com.marswars.subsystem.SubsystemIoBase;
import dev.doglog.DogLog;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.DataLogManager;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Commands;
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

    // creates mechs
    private RollerMech indexer_;
    private FlywheelMech flywheel_;
    // creates trajectory
    private LaunchTrajectory trajectory_long_range;
    private LaunchTrajectory trajectory_short_range;
    private LaunchTrajectory trajectory;
    // makes values to store the adjustments and current angle and speed
    private double shootingSpeed = 0.0;
    private double headingAngle = 0.0;
    private double headingAngleTotalAdj = 0.0;
    private double shootingSpeedTotalAdj = 0.0;
    private double exitVelocity = 0.0;
    // targets that can be updated depending on driverstaion color
    private Translation3d leftPassTarget = CONSTANTS.LEFT_PASS;
    private Translation3d rightPassTarget = CONSTANTS.RIGHT_PASS;
    private Translation3d hubTarget = CONSTANTS.HUB;

    private double tractionEffShooter = 0.65;

    private SendableChooser<Double> selectedAngleOfShooter;

    private static Translation2d translationStart = new Translation2d(3.5, 4.0);
    private static Rotation2d rotationStart = Rotation2d.fromDegrees(180);
    private static Pose2d startPose = new Pose2d(translationStart, rotationStart);

    public void completeBind() {
        selectedAngleOfShooter.onChange(this::selectTrajectory);
        SmartDashboard.putData("Angle Of Shooter", selectedAngleOfShooter);
    }

    public ShooterSubsystem() {
        super(ShooterStates.IDLE, new ShooterConstants());
        selectedAngleOfShooter = new SendableChooser<Double>();
        selectedAngleOfShooter.setDefaultOption("Scoring (55)", 55.0);
        selectedAngleOfShooter.addOption("Passing 2 (45)", 45.0);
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
        trajectory_long_range =
                new LaunchTrajectory(
                        getSubsystemKey(),
                        CONSTANTS.HUB,
                        CONSTANTS.LAUNCH_HEIGHT,
                        CONSTANTS.LAUNCH_ANGLE_LONG);
        trajectory_short_range =
                new LaunchTrajectory(
                        getSubsystemKey(),
                        CONSTANTS.HUB,
                        CONSTANTS.LAUNCH_HEIGHT,
                        CONSTANTS.LAUNCH_ANGLE_SHORT);
        trajectory_short_range.addVelocityPoint(3, 5);
        trajectory_long_range.addVelocityPoint(3, 5);
        trajectory = trajectory_short_range;

        DogLog.tunable(
                getSubsystemKey() + "Flywheel/EffFactor",
                CONSTANTS.TRACTION_EFF_SHOOTER,
                (val) -> tractionEffShooter = val);
        SmartDashboard.putData(
                "Reset Field Pose",
                Commands.runOnce(
                        () -> LocalizationSubsystem.getInstance().resetPoseEstimator(startPose)));
    }

    @Override
    public void handleStateTransition(ShooterStates wanted) {
        if (wanted == ShooterStates.IDLE) {
            system_state_ = ShooterStates.IDLE;
        } else if (wanted == ShooterStates.RELEASE_BALLS) {
            system_state_ = ShooterStates.RELEASE_BALLS;
        } else if (wanted == ShooterStates.REDUCED_SPEED) {
            system_state_ = ShooterStates.REDUCED_SPEED;
        } else if (wanted == ShooterStates.AUTO_SHOOT) {
            system_state_ = ShooterStates.AUTO_SHOOT;
        } else if (wanted == ShooterStates.FORCE_SHOOT) {
            system_state_ = ShooterStates.FORCE_SHOOT;
        } else if (wanted == ShooterStates.FORCE_SHOOT_SPINUP) {
            system_state_ = ShooterStates.FORCE_SHOOT_SPINUP;
        } else if (wanted == ShooterStates.AUTO_SHOOT_SET_SPEED) {
            system_state_ = ShooterStates.AUTO_SHOOT_SET_SPEED;
        } else if (wanted == ShooterStates.AUTO_SHOOT_SET_SPINUP) {
            system_state_ = ShooterStates.AUTO_SHOOT_SET_SPINUP;
        } else if (wanted == ShooterStates.MANUAL) {
            system_state_ = ShooterStates.MANUAL;
        } else if (wanted == ShooterStates.PROFILE) {
            system_state_ = ShooterStates.PROFILE;
        } else if (wanted == ShooterStates.SHOOT
                && (flywheel_.getCurrentVelocity()
                                < shootingSpeed - CONSTANTS.SHOOTING_SPEED_MINIMUM_VELOCITY
                        || flywheel_.getCurrentVelocity()
                                > shootingSpeed + CONSTANTS.SHOOTING_SPEED_MINIMUM_VELOCITY)) {
            system_state_ = ShooterStates.SPIN_UP;

        } else if (wanted == ShooterStates.SHOOT
                && shootingSpeed - CONSTANTS.SHOOTING_SPEED_MINIMUM_VELOCITY
                        < flywheel_.getCurrentVelocity()
                && checkNoShootDistance()) {
            system_state_ = ShooterStates.SHOOT;
        } else {
            system_state_ = ShooterStates.SPIN_UP;
        }
    }

    @Override
    public void updateLogic(double timestamp) {
        Pose2d current_pose =
                LocalizationSubsystem.getInstance()
                        .getFieldPose(); // makes a varible for current pose to be used in checking
        // field regions
        if (FieldRegions.LEFT_PASS_REGION.contains(current_pose)) {
            trajectory.setTarget(leftPassTarget);
        } else if (FieldRegions.RIGHT_PASS_REGION.contains(current_pose)) {
            trajectory.setTarget(rightPassTarget);
        } else if (FieldRegions.ALLIANCE_ZONE.contains(current_pose)) {
            trajectory.setTarget(hubTarget);
        }

        // Does trajectory calculations
        TrajectorySol solution = trajectory.getSolution(current_pose);
        headingAngle = solution.heading_angle - Units.degreesToRadians(180);
        exitVelocity = solution.velocity;

        shootingSpeed =
                solution.velocity
                        * 2.0
                        / CONSTANTS.SHOOTER_WHEEL_RADIUS_METERS
                        / tractionEffShooter;
        // updates the wanted target angle to the swerve subsystem
        SwerveSubsystem.getInstance()
                .setDesiredRotationLock(
                        Rotation2d.fromRadians(headingAngle + headingAngleTotalAdj));

        switch (system_state_) {
            case IDLE:
                indexer_.setTargetDutyCycle(0);
                flywheel_.setTargetDutyCycle(0);
                break;
            case REDUCED_SPEED:
                indexer_.setTargetVelocity(CONSTANTS.INDEXER_LOAD_SPEED);
                flywheel_.setTargetDutyCycle(CONSTANTS.SHOOT_DUTY_CYCLE_REDUCED);
                break;
            case SPIN_UP:
                indexer_.setTargetVelocity(CONSTANTS.INDEXER_LOAD_SPEED);
                flywheel_.setTargetVelocity(shootingSpeed + shootingSpeedTotalAdj);
                break;
            case SHOOT:
                flywheel_.setTargetVelocity(shootingSpeed + shootingSpeedTotalAdj);
                indexer_.setTargetVelocity(CONSTANTS.INDEXER_SHOOT_SPEED);
                break;
            case RELEASE_BALLS:
                flywheel_.setTargetVelocity(shootingSpeed + shootingSpeedTotalAdj);
                indexer_.setTargetVelocity(CONSTANTS.INDEXER_SHOOT_SPEED);
                break;
            case MANUAL:
                flywheel_.setTargetVelocity(shootingSpeedTotalAdj);
                indexer_.setTargetVelocity(CONSTANTS.INDEXER_SHOOT_SPEED);
                break;
            case AUTO_SHOOT:
                flywheel_.setTargetVelocity(shootingSpeed + shootingSpeedTotalAdj);
                indexer_.setTargetVelocity(CONSTANTS.INDEXER_SHOOT_SPEED);
                SwerveSubsystem.getInstance()
                        .setWantedState(SwerveStates.FIELD_CENTRIC_ROTATION_LOCK);
                break;
            case FORCE_SHOOT:
                flywheel_.setTargetVelocity(CONSTANTS.SHOOTER_SPEED_FORCE);
                indexer_.setTargetVelocity(CONSTANTS.INDEXER_SHOOT_SPEED);
                break;
            case FORCE_SHOOT_SPINUP:
                flywheel_.setTargetVelocity(CONSTANTS.SHOOTER_SPEED_FORCE);
                indexer_.setTargetVelocity(CONSTANTS.INDEXER_LOAD_SPEED);
                break;
            case AUTO_SHOOT_SET_SPEED:
                flywheel_.setTargetVelocity(CONSTANTS.SHOOTER_SPEED_AUTO_SPEED);
                indexer_.setTargetVelocity(CONSTANTS.INDEXER_SHOOT_SPEED);
                break;
            case AUTO_SHOOT_SET_SPINUP:
                flywheel_.setTargetVelocity(CONSTANTS.SHOOTER_SPEED_AUTO_SPEED);
                indexer_.setTargetVelocity(CONSTANTS.INDEXER_LOAD_SPEED);
                break;
            case PROFILE:
                break; // does nothing
        }
        // logs data
        DogLog.log(getSubsystemKey() + "TrajectorySolver/Valid", solution.valid);
        DogLog.log(
                getSubsystemKey() + "TrajectorySolver/LaunchAngle",
                Units.radiansToDegrees(solution.exit_angle));
        DogLog.log(
                getSubsystemKey() + "TrajectorySolver/LaunchHeading",
                Rotation2d.fromRadians(solution.heading_angle));
        DogLog.log(getSubsystemKey() + "TrajectorySolver/LaunchVelocity", solution.velocity);
        DogLog.log(
                getSubsystemKey() + "TrajectorySolver/Path",
                trajectory.getTrajectoryVisualization(
                        solution, LocalizationSubsystem.getInstance().getFieldPose()));
        DogLog.log(getSubsystemKey() + "canShoot", checkNoShootDistance());
        DogLog.log(
                getSubsystemKey() + "distanceFromHub",
                LocalizationSubsystem.getInstance()
                        .getFieldPose()
                        .getTranslation()
                        .getDistance(hubTarget.toTranslation2d()));
        DogLog.log(getSubsystemKey() + "AdjustmentAngle", headingAngleTotalAdj);
        DogLog.log(getSubsystemKey() + "AdjustmentSpeed", shootingSpeedTotalAdj);
    }

    // adds positive adjsutment to shooter target angle
    public void adjustAnglePos() {
        headingAngleTotalAdj = headingAngleTotalAdj + CONSTANTS.SHOOTER_ADJUSTMENTS_ANGLE;
        if (headingAngleTotalAdj > CONSTANTS.SHOOTER_ADJUSTMENTS_ANGLE_MAX) {
            headingAngleTotalAdj = CONSTANTS.SHOOTER_ADJUSTMENTS_ANGLE_MAX;
        }
    }

    // adds negative adjustment to shooter angle
    public void adjustAngleNeg() {
        headingAngleTotalAdj = headingAngleTotalAdj - CONSTANTS.SHOOTER_ADJUSTMENTS_ANGLE;
        if (headingAngleTotalAdj < -CONSTANTS.SHOOTER_ADJUSTMENTS_ANGLE_MAX) {
            headingAngleTotalAdj = -CONSTANTS.SHOOTER_ADJUSTMENTS_ANGLE_MAX;
        }
    }

    // adds positive adjustment to shooter speed
    public void adjustSpeedPos() {
        shootingSpeedTotalAdj = shootingSpeedTotalAdj + CONSTANTS.SHOOTER_ADJUSTMENTS_SPEED;
        if (shootingSpeedTotalAdj > CONSTANTS.SHOOTER_ADJUSTMENTS_SPEED_MAX) {
            shootingSpeedTotalAdj = CONSTANTS.SHOOTER_ADJUSTMENTS_SPEED_MAX;
        }
    }

    // adds negative adjustment to shooter speed
    public void adjustSpeedNeg() {
        shootingSpeedTotalAdj = shootingSpeedTotalAdj - CONSTANTS.SHOOTER_ADJUSTMENTS_SPEED;
        if (shootingSpeedTotalAdj < -CONSTANTS.SHOOTER_ADJUSTMENTS_SPEED_MAX) {
            shootingSpeedTotalAdj = -CONSTANTS.SHOOTER_ADJUSTMENTS_SPEED_MAX;
        }
    }

    // flips scoring targets depending on alliance side
    public void flipScoringTargets() {
        leftPassTarget = AllianceFlipUtil.apply(leftPassTarget);
        rightPassTarget = AllianceFlipUtil.apply(rightPassTarget);
        hubTarget = AllianceFlipUtil.apply(hubTarget);
        startPose = AllianceFlipUtil.apply(startPose);
    }

    // gets launch velocity
    public double getLaunchVelocity() {
        return exitVelocity;
    }

    // gets launch angle
    public double getLaunchAngle() {
        return trajectory.getFixedAngle();
    }

    // In simulation applies load to flywheel
    public void applyLoadFromBall(double load_torque) {
        flywheel_.applyLoadTorque(load_torque);
    }

    // checks distance from hub to see if fuel can score
    public boolean checkNoShootDistance() {
        return CONSTANTS.DISTANCE_FROM_HUB_TO_SCORE
                < LocalizationSubsystem.getInstance()
                        .getFieldPose()
                        .getTranslation()
                        .getDistance(hubTarget.toTranslation2d());
    }

    public void toggleFieldCentric() {
        if (SwerveSubsystem.getInstance().getSystemState()
                == SwerveStates.FIELD_CENTRIC_ROTATION_LOCK) {
            SwerveSubsystem.getInstance().setWantedState(SwerveStates.FIELD_CENTRIC);
        }
    }

    public void toggleFieldCentricRotationLock() {
        SwerveSubsystem.getInstance().setWantedState(SwerveStates.FIELD_CENTRIC_ROTATION_LOCK);
    }

    private void selectTrajectory(double angle) {
        if (angle == 70) {
            trajectory = trajectory_short_range;
            DataLogManager.log("changed shooting angle to 70");
        } else {
            trajectory = trajectory_long_range;
            DataLogManager.log("changed shooting angle to 50");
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
