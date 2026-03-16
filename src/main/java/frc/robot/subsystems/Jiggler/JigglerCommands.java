package frc.robot.subsystems.Jiggler;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.subsystems.Jiggler.JigglerConstants.JigglerStates;

public class JigglerCommands {
    public static Command setStatePickup() {
        return Commands.runOnce(
                () -> JigglerSubsystem.getInstance().setWantedState(JigglerStates.FORWARD));
    }

    public static Command setIntakeStateIdle() {
        return Commands.runOnce(
                () -> JigglerSubsystem.getInstance().setWantedState(JigglerStates.IDLE));
    }

    public static Command setIntakeStateReverse() {
        return Commands.runOnce(
                () -> JigglerSubsystem.getInstance().setWantedState(JigglerStates.REVERSE));
    }

    public static Command setPickupStatesPickup() {
        return Commands.startEnd(
                () -> JigglerSubsystem.getInstance().setWantedState(JigglerStates.FORWARD),
                () -> JigglerSubsystem.getInstance().setWantedState(JigglerStates.IDLE));
    }

    public static Command adjustJigglerPos() {
        return Commands.runOnce(() -> JigglerSubsystem.getInstance().adjustJigglerSpeedPos());
    }

    public static Command adjustJigglerNeg() {
        return Commands.runOnce(() -> JigglerSubsystem.getInstance().adjustJigglerSpeedNeg());
    }
}
