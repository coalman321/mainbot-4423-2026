package frc.robot.subsystems.intake;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.subsystems.intake.IntakeConstants.IntakeStates;

public class IntakeCommands {
    public static Command setIntakeStatePickup() {
        return Commands.runOnce(
                () -> IntakeSubsystem.getInstance().setWantedState(IntakeStates.PICKUP));
    }

    public static Command setIntakeStateIdle(){
        return Commands.runOnce(() -> IntakeSubsystem.getInstance().setWantedState(IntakeStates.IDLE));
    }

    public static Command setIntakeStateReverse() {
        return Commands.runOnce(
                () -> IntakeSubsystem.getInstance().setWantedState(IntakeStates.REVERSE));
    }

    public static Command pickup(){
        if(IntakeStates.REVERSE) {
            OI.ge
        }
    }
}
