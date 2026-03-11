package frc.robot.autos;

import com.marswars.auto.Auto;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import frc.robot.subsystems.climber.ClimberCommands;
import frc.robot.subsystems.intake.IntakeCommands;
import frc.robot.subsystems.shooter.ShooterCommands;
import frc.robot.subsystems.shooter.ShooterConstants.ShooterStates;
import frc.robot.subsystems.shooter.ShooterSubsystem;
import frc.robot.subsystems.swerve.SwerveConstants.SwerveStates;
import frc.robot.subsystems.swerve.SwerveSubsystem;

public class LeftScoreDepotClimb extends Auto {

        public LeftScoreDepotClimb() {
                // Register trajectories first
                // These should be loaded in the order they will be used to ensure correct start
                // poses
                loadTrajectory(ChoreoTraj.LeftScore.name());
                loadTrajectory(ChoreoTraj.LeftScoreDepot.name());
                loadTrajectory(ChoreoTraj.DepotScore.name());
                loadTrajectory(ChoreoTraj.DepotScoreClimb2.name());

                // Add commands here to execute during the auto
                addCommands(

                                // goes into scoring begging spot
                                ShooterCommands.setSpinup(),
                                IntakeCommands.setIntakeStatePickup(),
                                Commands.runOnce(
                                                () -> SwerveSubsystem.getInstance()
                                                                .setDesiredChoreoTrajectory(
                                                                                getTrajectory(ChoreoTraj.LeftScore
                                                                                                .name()))),
                                Commands.startEnd(
                                                () -> SwerveSubsystem.getInstance()
                                                                .setWantedState(SwerveStates.CHOREO_PATH),
                                                () -> SwerveSubsystem.getInstance()
                                                                .setWantedState(SwerveStates.FIELD_CENTRIC))
                                                .until(SwerveSubsystem.getInstance()::isAtChoreoSetpoint)
                                                .withTimeout(2),

                                // scores after pullout
                                Commands.runOnce(() -> ShooterCommands.toggleFieldCentricRotationLock()),
                                Commands.runOnce(
                                                () -> ShooterSubsystem.getInstance()
                                                                .setWantedState(ShooterStates.SHOOT)),
                                // scores after pullout
                                new WaitCommand(2),
                                Commands.runOnce(
                                                () -> ShooterSubsystem.getInstance()
                                                                .setWantedState(ShooterStates.SPIN_UP)),
                                Commands.runOnce(() -> ShooterCommands.toggleFieldCentric()),
                                // moves to outpost
                                Commands.runOnce(
                                                () -> SwerveSubsystem.getInstance()
                                                                .setDesiredChoreoTrajectory(
                                                                                getTrajectory(ChoreoTraj.LeftScoreDepot
                                                                                                .name()))),
                                Commands.startEnd(
                                                () -> SwerveSubsystem.getInstance()
                                                                .setWantedState(SwerveStates.CHOREO_PATH),
                                                () -> SwerveSubsystem.getInstance()
                                                                .setWantedState(SwerveStates.FIELD_CENTRIC))
                                                .until(SwerveSubsystem.getInstance()::isAtChoreoSetpoint)
                                                .withTimeout(2),

                                // moves to outpost scoring

                                Commands.runOnce(
                                                () -> SwerveSubsystem.getInstance()
                                                                .setDesiredChoreoTrajectory(
                                                                                getTrajectory(ChoreoTraj.DepotScore
                                                                                                .name()))),
                                Commands.startEnd(
                                                () -> SwerveSubsystem.getInstance()
                                                                .setWantedState(SwerveStates.CHOREO_PATH),
                                                () -> SwerveSubsystem.getInstance()
                                                                .setWantedState(SwerveStates.FIELD_CENTRIC))
                                                .until(SwerveSubsystem.getInstance()::isAtChoreoSetpoint)
                                                .withTimeout(2),

                                // scores in outpost scoring
                                Commands.runOnce(
                                                () -> ShooterSubsystem.getInstance()
                                                                .setWantedState(ShooterStates.SHOOT)),
                                new WaitCommand(3),
                                Commands.runOnce(
                                                () -> ShooterSubsystem.getInstance()
                                                                .setWantedState(ShooterStates.SPIN_UP)),
                                Commands.runOnce(
                                                () -> SwerveSubsystem.getInstance()
                                                                .setDesiredChoreoTrajectory(
                                                                                getTrajectory(ChoreoTraj.DepotScoreClimb2
                                                                                                .name()))),
                                Commands.startEnd(
                                                () -> SwerveSubsystem.getInstance()
                                                                .setWantedState(SwerveStates.CHOREO_PATH),
                                                () -> SwerveSubsystem.getInstance()
                                                                .setWantedState(SwerveStates.FIELD_CENTRIC))
                                                .until(SwerveSubsystem.getInstance()::isAtChoreoSetpoint)
                                                .withTimeout(2),
                                ClimberCommands.toggleClimb());

                // NEED TO ADD CLIMB COMMAND

        }
}
