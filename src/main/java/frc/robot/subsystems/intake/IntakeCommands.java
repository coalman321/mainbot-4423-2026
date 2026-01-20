package frc.robot.subsystems.intake;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.subsystems.intake.IntakeConstants.IntakeStates;
import frc.robot.subsystems.shooter.ShooterSubsystem;
import frc.robot.subsystems.shooter.ShooterConstants.ShooterStates;

public class IntakeCommands {
    public static Command setIntakeStateDeploy(){
        return Commands.startEnd(() -> IntakeSubsystem.getInstance().setWantedState(IntakeStates.DEPLOY), () -> ShooterSubsystem.getInstance().setWantedState(ShooterStates.IDLE));
    }

    public static Command setIntakeStateRetract(){
        return Commands.startEnd(() -> IntakeSubsystem.getInstance().setWantedState(IntakeStates.RETRACT), () -> ShooterSubsystem.getInstance().setWantedState(ShooterStates.IDLE)); 
    }
}
