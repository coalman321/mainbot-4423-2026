package frc.robot.autos;

import com.marswars.auto.Auto;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import frc.robot.subsystems.intake.IntakeConstants.IntakeStates;
import frc.robot.subsystems.intake.IntakeSubsystem;
import frc.robot.subsystems.shooter.ShooterConstants.ShooterStates;
import frc.robot.subsystems.shooter.ShooterSubsystem;
import frc.robot.subsystems.swerve.SwerveConstants.SwerveStates;
import frc.robot.subsystems.swerve.SwerveSubsystem;

public class CenterScoreDepotClimb extends Auto {

    public CenterScoreDepotClimb() {
        // Register trajectories first
        // These should be loaded in the order they will be used to ensure correct start poses
        loadTrajectory(ChoreoTraj.MiddleScore.name());
        loadTrajectory(ChoreoTraj.MiddleScoreDepot.name());
        loadTrajectory(ChoreoTraj.DepotScore.name());
        loadTrajectory(ChoreoTraj.DepotScoreClimb1.name());

        // Add commands here to execute during the auto
        addCommands(

                // goes into scoring begging spot
                Commands.runOnce(
                        () -> ShooterSubsystem.getInstance().setWantedState(ShooterStates.SPIN_UP)),
                Commands.runOnce(
                        () -> IntakeSubsystem.getInstance().setWantedState(IntakeStates.PICKUP)),
                Commands.runOnce(
                        () ->
                                SwerveSubsystem.getInstance()
                                        .setDesiredChoreoTrajectory(
                                                getTrajectory(ChoreoTraj.MiddleScore.name()))),
                Commands.runOnce(
                        () -> ShooterSubsystem.getInstance().setWantedState(ShooterStates.SCORING)),
                Commands.startEnd(
                                () ->
                                        SwerveSubsystem.getInstance()
                                                .setWantedState(SwerveStates.CHOREO_PATH),
                                () ->
                                        SwerveSubsystem.getInstance()
                                                .setWantedState(SwerveStates.FIELD_CENTRIC))
                        .until(SwerveSubsystem.getInstance()::isAtChoreoSetpoint)
                        .withTimeout(2),

                // scores after pullout
                new WaitCommand(2),
                Commands.runOnce(
                        () -> ShooterSubsystem.getInstance().setWantedState(ShooterStates.SPIN_UP)),

                // moves to outpost
                Commands.runOnce(
                        () ->
                                SwerveSubsystem.getInstance()
                                        .setDesiredChoreoTrajectory(
                                                getTrajectory(ChoreoTraj.MiddleScoreDepot.name()))),
                Commands.startEnd(
                                () ->
                                        SwerveSubsystem.getInstance()
                                                .setWantedState(SwerveStates.CHOREO_PATH),
                                () ->
                                        SwerveSubsystem.getInstance()
                                                .setWantedState(SwerveStates.FIELD_CENTRIC))
                        .until(SwerveSubsystem.getInstance()::isAtChoreoSetpoint)
                        .withTimeout(2),

                // moves to outpost scoring

                Commands.runOnce(
                        () ->
                                SwerveSubsystem.getInstance()
                                        .setDesiredChoreoTrajectory(
                                                getTrajectory(ChoreoTraj.DepotScore.name()))),
                Commands.startEnd(
                                () ->
                                        SwerveSubsystem.getInstance()
                                                .setWantedState(SwerveStates.CHOREO_PATH),
                                () ->
                                        SwerveSubsystem.getInstance()
                                                .setWantedState(SwerveStates.FIELD_CENTRIC))
                        .until(SwerveSubsystem.getInstance()::isAtChoreoSetpoint)
                        .withTimeout(2),

                // scores in outpost scoring
                Commands.runOnce(
                        () -> ShooterSubsystem.getInstance().setWantedState(ShooterStates.SCORING)),
                new WaitCommand(3),
                Commands.runOnce(
                        () -> ShooterSubsystem.getInstance().setWantedState(ShooterStates.SPIN_UP)),
                Commands.runOnce(
                        () ->
                                SwerveSubsystem.getInstance()
                                        .setDesiredChoreoTrajectory(
                                                getTrajectory(ChoreoTraj.DepotScoreClimb1.name()))),
                Commands.startEnd(
                                () ->
                                        SwerveSubsystem.getInstance()
                                                .setWantedState(SwerveStates.CHOREO_PATH),
                                () ->
                                        SwerveSubsystem.getInstance()
                                                .setWantedState(SwerveStates.FIELD_CENTRIC))
                        .until(SwerveSubsystem.getInstance()::isAtChoreoSetpoint)
                        .withTimeout(2));

        // NEED TO ADD CLIMB COMMAND

    }
}
