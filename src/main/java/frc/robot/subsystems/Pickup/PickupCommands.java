package frc.robot.subsystems.Pickup;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.subsystems.Pickup.PickupConstants.PickupStates;

// import frc.robot.subsystems.intake.IntakeConstants.IntakeStates;
// import frc.robot.subsystems.intake.IntakeSubsystem;

public class PickupCommands {
    public static Command togglePickupStatesPickup() {
        return Commands.startEnd(
                () -> PickupSubsystem.getInstance().setWantedState(PickupStates.PICKUP),
                () -> PickupSubsystem.getInstance().setWantedState(PickupStates.IDLE));
    }

    public static Command setPickupStatesPickup() {
        return Commands.runOnce(
                () -> PickupSubsystem.getInstance().setWantedState(PickupStates.PICKUP));
    }

    public static Command setPickupStatesIdle() {
        return Commands.runOnce(
                () -> PickupSubsystem.getInstance().setWantedState(PickupStates.IDLE));
    }

    public static Command togglePickupStatesReverse() {
        return Commands.startEnd(
                () -> PickupSubsystem.getInstance().setWantedState(PickupStates.REVERSE),
                () -> PickupSubsystem.getInstance().setWantedState(PickupStates.PICKUP));
    }
}
