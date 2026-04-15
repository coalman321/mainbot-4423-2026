package frc.robot.subsystems.shooter;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.subsystems.shooter.ShooterConstants.ShooterStates;
import frc.robot.subsystems.swerve.SwerveConstants.SwerveStates;
import frc.robot.subsystems.swerve.SwerveSubsystem;

public class ShooterCommands {

    public static Command AdjustAnglePos() {
        return Commands.runOnce(() -> ShooterSubsystem.getInstance().adjustAnglePos());
    }

    public static Command AdjustAngleNeg() {
        return Commands.runOnce(() -> ShooterSubsystem.getInstance().adjustAngleNeg());
    }

    public static Command AdjustSpeedPos() {
        return Commands.runOnce(() -> ShooterSubsystem.getInstance().adjustSpeedPos());
    }

    public static Command AdjustSpeedNeg() {
        return Commands.runOnce(() -> ShooterSubsystem.getInstance().adjustSpeedNeg());
    }

    public static Command Shoot() {
        return Commands.startEnd(
                () -> ShooterSubsystem.getInstance().setWantedState(ShooterStates.SHOOT),
                () -> ShooterSubsystem.getInstance().setWantedState(ShooterStates.SPIN_UP));
    }

    public static Command releaseBalls() {
        return Commands.startEnd(
                () -> ShooterSubsystem.getInstance().setWantedState(ShooterStates.RELEASE_BALLS),
                () -> ShooterSubsystem.getInstance().setWantedState(ShooterStates.SPIN_UP));
    }

    public static Command ReduceSpeed() {
        return Commands.runOnce(
                () -> ShooterSubsystem.getInstance().setWantedState(ShooterStates.REDUCED_SPEED));
    }

    public static Command shooterIdle() {
        return Commands.runOnce(
                () -> ShooterSubsystem.getInstance().setWantedState(ShooterStates.IDLE));
    }

    public static Command setSpinup() {
        return Commands.runOnce(
                () -> ShooterSubsystem.getInstance().setWantedState(ShooterStates.SPIN_UP));
    }

    public static Command setManualMode() {
        return Commands.runOnce(
                () -> ShooterSubsystem.getInstance().setWantedState(ShooterStates.MANUAL));
    }

    public static Command toggleRotationLock() {
        return Commands.startEnd(
                () -> ShooterSubsystem.getInstance().toggleFieldCentricRotationLock(),
                () -> ShooterSubsystem.getInstance().toggleFieldCentric());
    }

    public static Command toggleBrakeMode() {
        return Commands.startEnd(
                () -> SwerveSubsystem.getInstance().setWantedState(SwerveStates.BRAKE),
                () -> SwerveSubsystem.getInstance().setWantedState(SwerveStates.FIELD_CENTRIC));
    }

    public static Command autoShoot() {
        return Commands.runOnce(
                () -> ShooterSubsystem.getInstance().setWantedState(ShooterStates.AUTO_SHOOT));
    }

    public static Command forceShoot() {
        return Commands.startEnd(
                () -> ShooterSubsystem.getInstance().setWantedState(ShooterStates.FORCE_SHOOT),
                () ->
                        ShooterSubsystem.getInstance()
                                .setWantedState(ShooterStates.FORCE_SHOOT_SPINUP));
    }

    public static Command autoShootSetSpinup() {
        return Commands.runOnce(
                () ->
                        ShooterSubsystem.getInstance()
                                .setWantedState(ShooterStates.AUTO_SHOOT_SET_SPINUP));
    }

    public static Command autoShootSetSpeed() {
        return Commands.runOnce(
                () ->
                        ShooterSubsystem.getInstance()
                                .setWantedState(ShooterStates.AUTO_SHOOT_SET_SPEED));
    }
}
