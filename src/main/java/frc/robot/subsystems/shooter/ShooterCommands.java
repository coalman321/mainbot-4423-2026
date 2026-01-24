package frc.robot.subsystems.shooter;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;

public class ShooterCommands {
 
    public static Command AdjustAnglePos(){
     return Commands.runOnce(() -> ShooterSubsystem.getInstance().adjustAngle(2));
    } 
    public static Command AdjustAngleNeg(){
     return Commands.runOnce(() -> ShooterSubsystem.getInstance().adjustAngle(-2));
    } 
    public static Command AdjustSpeedPos(){
     return Commands.runOnce(() -> ShooterSubsystem.getInstance().adjustSpeed(2));
    } 
     public static Command AdjustSpeedNeg(){
     return Commands.runOnce(() -> ShooterSubsystem.getInstance().adjustSpeed(-2));
    }
} 