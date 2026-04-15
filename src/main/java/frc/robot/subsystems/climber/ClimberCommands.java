package frc.robot.subsystems.climber;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.subsystems.climber.ClimberConstants.ClimberStates;

public class ClimberCommands {

    public static Command toggleClimb() {
        return Commands.startEnd(
                () -> ClimberSubsystem.getInstance().setWantedState(ClimberStates.READY),
                () -> ClimberSubsystem.getInstance().setWantedState(ClimberStates.CLIMBING_UP));
    }

    public static Command stowClimber() {
        return Commands.runOnce(
                () -> ClimberSubsystem.getInstance().setWantedState(ClimberStates.STOWED));
    }

    public static Command adjClimberPos() {
        return Commands.startEnd(
                () -> ClimberSubsystem.getInstance().setWantedState(ClimberStates.ADJUST_POS),
                () -> ClimberSubsystem.getInstance().setWantedState(ClimberStates.IDLE));
    }

    public static Command adjClimberNeg() {
        return Commands.startEnd(
                () -> ClimberSubsystem.getInstance().setWantedState(ClimberStates.ADJUST_NEG),
                () -> ClimberSubsystem.getInstance().setWantedState(ClimberStates.IDLE));
    }

    public static Command readyClimber() {
        return Commands.runOnce(
                () -> ClimberSubsystem.getInstance().setWantedState(ClimberStates.READY));
    }

    public static Command climbRobot() {
        return Commands.runOnce(
                () -> ClimberSubsystem.getInstance().setWantedState(ClimberStates.CLIMBING_UP));
    }
}
