package frc.robot.autos;

import com.marswars.auto.Auto;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import frc.robot.subsystems.Pickup.PickupCommands;
import frc.robot.subsystems.climber.ClimberCommands;
import frc.robot.subsystems.intake.IntakeCommands;
import frc.robot.subsystems.shooter.ShooterCommands;
import frc.robot.subsystems.shooter.ShooterConstants.ShooterStates;
import frc.robot.subsystems.shooter.ShooterSubsystem;
import frc.robot.subsystems.swerve.SwerveConstants.SwerveStates;
import frc.robot.subsystems.swerve.SwerveSubsystem;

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
                ShooterCommands.autoShoot()
        );
    }
}
