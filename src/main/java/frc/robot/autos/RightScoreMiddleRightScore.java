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

public class RightScoreMiddleRightScore extends Auto {
    public RightScoreMiddleRightScore() {

        loadTrajectory(ChoreoTraj.RightScore.name());
        loadTrajectory(ChoreoTraj.RightScoreMiddle.name());
        loadTrajectory(ChoreoTraj.MiddlePickupRight.name());
        loadTrajectory(ChoreoTraj.MiddleRightScore.name());

        addCommands(

                // goes into scoring begging spot
                ShooterCommands.setSpinup().withTimeout(0.1),
                PickupCommands.setPickupStatesPickup().withTimeout(0.1),
                Commands.runOnce(
                        () ->
                                SwerveSubsystem.getInstance()
                                        .setDesiredChoreoTrajectory(
                                                getTrajectory(ChoreoTraj.RightScore.name()))),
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
                new WaitCommand(2),
                Commands.runOnce(
                        () -> ShooterSubsystem.getInstance().setWantedState(ShooterStates.SPIN_UP)).withTimeout(0.1),
                // moves to outpost
                Commands.runOnce(
                        () ->
                                SwerveSubsystem.getInstance()
                                        .setDesiredChoreoTrajectory(
                                                getTrajectory(ChoreoTraj.RightScoreMiddle.name()))),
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
                                SwerveSubsystem.getInstance()
                                        .setDesiredChoreoTrajectory(
                                                getTrajectory(
                                                        ChoreoTraj.MiddlePickupRight.name()))),
                Commands.startEnd(
                                () ->
                                        SwerveSubsystem.getInstance()
                                                .setWantedState(SwerveStates.CHOREO_PATH),
                                () ->
                                        SwerveSubsystem.getInstance()
                                                .setWantedState(SwerveStates.FIELD_CENTRIC))
                        .until(SwerveSubsystem.getInstance()::isAtChoreoSetpoint)
                        .withTimeout(4.5),
                Commands.runOnce(
                        () -> ShooterSubsystem.getInstance().setWantedState(ShooterStates.SPIN_UP)).withTimeout(0.1),
                Commands.runOnce(
                        () ->
                                SwerveSubsystem.getInstance()
                                        .setDesiredChoreoTrajectory(
                                                getTrajectory(ChoreoTraj.MiddleRightScore.name()))),
                Commands.startEnd(
                                () ->
                                        SwerveSubsystem.getInstance()
                                                .setWantedState(SwerveStates.CHOREO_PATH),
                                () ->
                                        SwerveSubsystem.getInstance()
                                                .setWantedState(SwerveStates.FIELD_CENTRIC))
                        .until(SwerveSubsystem.getInstance()::isAtChoreoSetpoint)
                        .withTimeout(3),
                Commands.runOnce(
                        () ->
                                ShooterSubsystem.getInstance()
                                        .setWantedState(ShooterStates.AUTO_SHOOT)));
    }
}
