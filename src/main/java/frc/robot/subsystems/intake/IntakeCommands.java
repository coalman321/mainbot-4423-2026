package frc.robot.subsystems.intake;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.subsystems.intake.IntakeConstants.IntakeStates;

public class IntakeCommands {
    public static Command setIntakeStatePickup() {
        return Commands.run(
                () -> IntakeSubsystem.getInstance().setWantedState(IntakeStates.PICKUP));
    }

    public static Command setIntakeStateRetract() {
        return Commands.run(
                () -> IntakeSubsystem.getInstance().setWantedState(IntakeStates.RETRACT));
    }

    public static Command setIntakeStateReverse() {
        return Commands.run(
                () -> IntakeSubsystem.getInstance().setWantedState(IntakeStates.REVERSE));
    }
}
