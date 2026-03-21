package frc.robot.autos;

import com.marswars.auto.Auto;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import frc.robot.subsystems.Pickup.PickupCommands;
import frc.robot.subsystems.shooter.ShooterCommands;
import frc.robot.subsystems.shooter.ShooterConstants.ShooterStates;
import frc.robot.subsystems.shooter.ShooterSubsystem;
import frc.robot.subsystems.swerve.SwerveConstants.SwerveStates;
import frc.robot.subsystems.swerve.SwerveSubsystem;

public class LeftScoreMiddleLeftScore extends Auto {
    public LeftScoreMiddleLeftScore() {

        loadTrajectory(ChoreoTraj.LeftScore.name());
        loadTrajectory(ChoreoTraj.LeftScoreMiddle.name());
        loadTrajectory(ChoreoTraj.MiddlePickupLeft.name());
        loadTrajectory(ChoreoTraj.MiddleLeftScore.name());

        addCommands(

                // goes into scoring begging spot
                ShooterCommands.setSpinup(),
                PickupCommands.setPickupStatesPickup().withTimeout(0.1),
                Commands.runOnce(
                        () ->
                                SwerveSubsystem.getInstance()
                                        .setDesiredChoreoTrajectory(
                                                getTrajectory(ChoreoTraj.LeftScore.name()))),
                Commands.startEnd(
                                () ->
                                        SwerveSubsystem.getInstance()
                                                .setWantedState(SwerveStates.CHOREO_PATH),
                                () ->
                                        SwerveSubsystem.getInstance()
                                                .setWantedState(SwerveStates.FIELD_CENTRIC))
                        .until(SwerveSubsystem.getInstance()::isAtChoreoSetpoint)
                        .withTimeout(3),

                // scores after pullout
                Commands.runOnce(
                        () ->
                                ShooterSubsystem.getInstance()
                                        .setWantedState(ShooterStates.AUTO_SHOOT)),
                // scores after pullout
                new WaitCommand(1),
                Commands.runOnce(
                        () -> ShooterSubsystem.getInstance().setWantedState(ShooterStates.SPIN_UP)),
                // moves to outpost
                Commands.runOnce(
                        () ->
                                SwerveSubsystem.getInstance()
                                        .setDesiredChoreoTrajectory(
                                                getTrajectory(ChoreoTraj.LeftScoreMiddle.name()))),
                Commands.startEnd(
                                () ->
                                        SwerveSubsystem.getInstance()
                                                .setWantedState(SwerveStates.CHOREO_PATH),
                                () ->
                                        SwerveSubsystem.getInstance()
                                                .setWantedState(SwerveStates.FIELD_CENTRIC))
                        .until(SwerveSubsystem.getInstance()::isAtChoreoSetpoint)
                        .withTimeout(7),
                Commands.runOnce(
                        () ->
                                SwerveSubsystem.getInstance()
                                        .setDesiredChoreoTrajectory(
                                                getTrajectory(ChoreoTraj.MiddlePickupLeft.name()))),
                Commands.startEnd(
                                () ->
                                        SwerveSubsystem.getInstance()
                                                .setWantedState(SwerveStates.CHOREO_PATH),
                                () ->
                                        SwerveSubsystem.getInstance()
                                                .setWantedState(SwerveStates.FIELD_CENTRIC))
                        .until(SwerveSubsystem.getInstance()::isAtChoreoSetpoint)
                        .withTimeout(6),
                Commands.runOnce(
                        () ->
                                ShooterSubsystem.getInstance()
                                        .setWantedState(ShooterStates.SPIN_UP)),
                Commands.runOnce(
                        () ->
                                SwerveSubsystem.getInstance()
                                        .setDesiredChoreoTrajectory(
                                                getTrajectory(ChoreoTraj.MiddleLeftScore.name()))),
                Commands.startEnd(
                                () ->
                                        SwerveSubsystem.getInstance()
                                                .setWantedState(SwerveStates.CHOREO_PATH),
                                () ->
                                        SwerveSubsystem.getInstance()
                                                .setWantedState(SwerveStates.FIELD_CENTRIC))
                        .until(SwerveSubsystem.getInstance()::isAtChoreoSetpoint)
                        .withTimeout(3.5),
                Commands.runOnce(
                        () ->
                                ShooterSubsystem.getInstance()
                                        .setWantedState(ShooterStates.AUTO_SHOOT)));
    }
}
