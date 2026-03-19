package frc.robot.autos;

import com.marswars.auto.Auto;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import frc.robot.subsystems.Pickup.PickupCommands;
import frc.robot.subsystems.shooter.ShooterCommands;
import frc.robot.subsystems.shooter.ShooterConstants.ShooterStates;
import frc.robot.subsystems.shooter.ShooterSubsystem;

public class Shoot extends Auto {

    public Shoot() {
        // Register trajectories first
        // These should be loaded in the order they will be used to ensure correct start
        // poses

        // Add commands here to execute during the auto
        addCommands(

                // goes into scoring begging spot
                ShooterCommands.setSpinup(),
                PickupCommands.setPickupStatesPickup(),
                new WaitCommand(2),
                Commands.runOnce(
                        () ->
                                ShooterSubsystem.getInstance()
                                        .setWantedState(ShooterStates.AUTO_SHOOT)));
    }
}
