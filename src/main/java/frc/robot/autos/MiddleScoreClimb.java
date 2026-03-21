package frc.robot.autos;

import com.marswars.auto.Auto;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import frc.robot.subsystems.Pickup.PickupCommands;
import frc.robot.subsystems.climber.ClimberCommands;
import frc.robot.subsystems.shooter.ShooterCommands;
import frc.robot.subsystems.shooter.ShooterConstants.ShooterStates;
import frc.robot.subsystems.shooter.ShooterSubsystem;
import frc.robot.subsystems.swerve.SwerveConstants.SwerveStates;
import frc.robot.subsystems.swerve.SwerveSubsystem;

public class MiddleScoreClimb extends Auto {

    public MiddleScoreClimb() {
        // Register trajectories first
        // These should be loaded in the order they will be used to ensure correct start
        // poses
        loadTrajectory(ChoreoTraj.MiddleScoreClimb.name());
        // Add commands here to execute during the auto
        addCommands(
                ShooterCommands.setSpinup(),
                PickupCommands.setPickupStatesPickup(),
                ClimberCommands.readyClimber(),
                Commands.runOnce(
                        () ->
                                SwerveSubsystem.getInstance()
                                        .setDesiredChoreoTrajectory(
                                                getTrajectory(ChoreoTraj.MiddleScoreClimb.name()))),
                Commands.startEnd(
                                () ->
                                        SwerveSubsystem.getInstance()
                                                .setWantedState(SwerveStates.CHOREO_PATH),
                                () ->
                                        SwerveSubsystem.getInstance()
                                                .setWantedState(SwerveStates.FIELD_CENTRIC))
                        .until(SwerveSubsystem.getInstance()::isAtChoreoSetpoint)
                        .withTimeout(5),
                Commands.runOnce(
                        () ->
                                ShooterSubsystem.getInstance()
                                        .setWantedState(ShooterStates.AUTO_SHOOT)),
                new WaitCommand(2),
                ClimberCommands.climbRobot());
    }
}
