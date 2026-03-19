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

public class LeftScoreMiddleScoreClimb extends Auto {
        public LeftScoreMiddleScoreClimb() {

                loadTrajectory(ChoreoTraj.LeftScore.name());
                loadTrajectory(ChoreoTraj.LeftScoreMiddle.name());
                loadTrajectory(ChoreoTraj.MiddlePickupLeftRight.name());
                loadTrajectory(ChoreoTraj.PickupLeftRightScore.name());
                loadTrajectory(ChoreoTraj.LeftRightScoreClimb.name());

                addCommands(

                                // goes into scoring begging spot
                                ShooterCommands.setSpinup(),
                                PickupCommands.setPickupStatesPickup().withTimeout(0.1),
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
                                Commands.runOnce(
                                                () -> ShooterSubsystem.getInstance()
                                                                .setWantedState(ShooterStates.AUTO_SHOOT)),
                                // scores after pullout
                                new WaitCommand(2),
                                Commands.runOnce(
                                                () -> ShooterSubsystem.getInstance()
                                                                .setWantedState(ShooterStates.SPIN_UP)),
                                // moves to outpost
                                Commands.runOnce(
                                                () -> SwerveSubsystem.getInstance()
                                                                .setDesiredChoreoTrajectory(
                                                                                getTrajectory(ChoreoTraj.LeftScoreMiddle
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
                                                                                getTrajectory(
                                                                                                ChoreoTraj.MiddlePickupLeftRight
                                                                                                                .name()))),
                                Commands.startEnd(
                                                () -> SwerveSubsystem.getInstance()
                                                                .setWantedState(SwerveStates.CHOREO_PATH),
                                                () -> SwerveSubsystem.getInstance()
                                                                .setWantedState(SwerveStates.FIELD_CENTRIC))
                                                .until(SwerveSubsystem.getInstance()::isAtChoreoSetpoint)
                                                .withTimeout(2),
                                Commands.runOnce(
                                                () -> SwerveSubsystem.getInstance()
                                                                .setDesiredChoreoTrajectory(
                                                                                getTrajectory(
                                                                                                ChoreoTraj.PickupLeftRightScore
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
                                                                .setWantedState(ShooterStates.AUTO_SHOOT)),
                                // scores after pullout
                                new WaitCommand(2),
                                Commands.runOnce(
                                                () -> ShooterSubsystem.getInstance()
                                                                .setWantedState(ShooterStates.SPIN_UP)));
                //                 ClimberCommands.toggleClimb(),
                //                 Commands.runOnce(
                //                                 () -> SwerveSubsystem.getInstance()
                //                                                 .setDesiredChoreoTrajectory(
                //                                                                 getTrajectory(
                //                                                                                 ChoreoTraj.LeftRightScoreClimb
                //                                                                                                 .name()))),
                //                 Commands.startEnd(
                //                                 () -> SwerveSubsystem.getInstance()
                //                                                 .setWantedState(SwerveStates.CHOREO_PATH),
                //                                 () -> SwerveSubsystem.getInstance()
                //                                                 .setWantedState(SwerveStates.FIELD_CENTRIC))
                //                                 .until(SwerveSubsystem.getInstance()::isAtChoreoSetpoint)
                //                                 .withTimeout(2),

                //                 new WaitCommand(2));
                // ClimberCommands.toggleClimb();
        }
}
