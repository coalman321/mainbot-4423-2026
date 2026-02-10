package frc.robot.subsystems.climber;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.subsystems.climber.ClimberConstants.ClimberStates;

public class ClimberCommands {

    public static Command deployClimber() {
        return Commands.startEnd(() -> ClimberSubsystem.getInstance().setWantedState(ClimberStates.READY),
                () -> ClimberSubsystem.getInstance().setWantedState(ClimberStates.IDLE));
    }

    public static Command toggleClimb() {
        return Commands.startEnd(
                () -> ClimberSubsystem.getInstance().setWantedState(ClimberStates.CLIMBING_UP),
                () -> ClimberSubsystem.getInstance().setWantedState(ClimberStates.READY));
    }
}
