// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import dev.doglog.DogLog;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.subsystems.Jiggler.JigglerCommands;
import frc.robot.subsystems.Pickup.PickupCommands;
import frc.robot.subsystems.climber.ClimberCommands;
import frc.robot.subsystems.climber.ClimberSubsystem;
import frc.robot.subsystems.localization.LocalizationSubsystem;
import frc.robot.subsystems.shooter.ShooterCommands;
import frc.robot.subsystems.swerve.SwerveSubsystem;
import java.util.Optional;

public abstract class OI {

    // Sets up both controllers
    private static CommandXboxController driver_controller_ = new CommandXboxController(0);
    private static CommandXboxController operator_controller_ = new CommandXboxController(1);

    //private static Translation2d translationStart = new Translation2d(3.5, 4.0);
    //private static Rotation2d rotationStart = Rotation2d.fromDegrees(180);

    //private static Pose2d startPose = new Pose2d(translationStart, rotationStart);

    public static void configureBindings() {
        DriverStation.silenceJoystickConnectionWarning(true);

        // Driver Controls
        driver_controller_.rightStick().onTrue(SwerveSubsystem.getInstance().toggleFieldCentric());

        driver_controller_.rightTrigger().whileTrue(ShooterCommands.Shoot());
        driver_controller_.leftBumper().whileTrue(ShooterCommands.releaseBalls());
        driver_controller_.y().onTrue(ShooterCommands.ReduceSpeed());
        driver_controller_.b().onTrue(ShooterCommands.shooterIdle());
        driver_controller_.start().onTrue(ShooterCommands.setManualMode());
        driver_controller_.leftTrigger().whileTrue(ShooterCommands.toggleRotationLock());

        driver_controller_.leftBumper().onTrue(PickupCommands.setPickupStatesReverse());
        driver_controller_.a().toggleOnTrue(PickupCommands.togglePickupStatesPickup());
        driver_controller_.rightBumper().whileTrue(PickupCommands.setPickupStatesReverse());

        // Operator Controls
        operator_controller_.povDown().whileTrue(ShooterCommands.AdjustSpeedNeg());
        operator_controller_.povUp().whileTrue(ShooterCommands.AdjustSpeedPos());
        operator_controller_.povLeft().onTrue(ShooterCommands.AdjustAnglePos());
        operator_controller_.povRight().onTrue(ShooterCommands.AdjustAngleNeg());
        operator_controller_.b().toggleOnTrue(ShooterCommands.toggleBrakeMode());
        operator_controller_.back().whileTrue(ShooterCommands.forceShoot());

        operator_controller_.x().toggleOnTrue(ClimberCommands.toggleClimb());
        operator_controller_.start().onTrue(ClimberCommands.stowClimber());
        operator_controller_.rightTrigger().toggleOnTrue(ClimberCommands.adjClimberPos());
        operator_controller_.leftTrigger().toggleOnTrue(ClimberCommands.adjClimberNeg());

        operator_controller_.rightBumper().toggleOnTrue(JigglerCommands.setPickupStatesPickup());
        operator_controller_.a().onTrue(JigglerCommands.adjustJigglerNeg());
        operator_controller_.y().onTrue(JigglerCommands.adjustJigglerPos());

        SmartDashboard.putData(
                "Set Wheel Offsets",
                SwerveSubsystem.getInstance().setModuleOffsets().ignoringDisable(true));
        SmartDashboard.putData(
                "Zero Yaw", SwerveSubsystem.getInstance().zeroGyroYaw().ignoringDisable(true));
        SmartDashboard.putData(
                "Zero Climber Angle",
                ClimberSubsystem.getInstance().zeroClimberAngle().ignoringDisable(true));
        // SmartDashboard.putData(
        //         "Reset Field Pose",
        //         Commands.runOnce(
        //                 () -> LocalizationSubsystem.getInstance().resetPoseEstimator(startPose)));
        // driver_controller_.a().whileTrue(Commands.startEnd(() ->
        // Superstructure.getInstance().requestMove(Targets.L3), () ->
        // Superstructure.getInstance().requestMove(Targets.CORAL_INTAKE)));

    }

    /**
     * @return driver controller left joystick x axis scaled quadratically
     */
    public static double getDriverJoystickLeftX() {
        return driver_controller_.getLeftX();
    }

    /**
     * @return driver controller left joystick y axis scaled quadratically
     */
    public static double getDriverJoystickLeftY() {
        return driver_controller_.getLeftY();
    }

    /**
     * @return driver controller right joystick x axis scaled quadratically
     */
    public static double getDriverJoystickRightX() {
        return driver_controller_.getRightX();
    }

    /**
     * @return driver controller joystick pov angle in degs. empty if nothing is pressed
     */
    public static Optional<Rotation2d> getDriverJoystickPOV() {
        int pov = driver_controller_.getHID().getPOV();
        return (pov != -1) ? Optional.of(Rotation2d.fromDegrees(pov)) : Optional.empty();
    }

    // GAME TIME STUFF FOR FRC

    public static void isHubActive() {
        Optional<Alliance> alliance = DriverStation.getAlliance();

        boolean hubActive;
        boolean redInactiveFirst = false;

        if (alliance.isEmpty()) {
            hubActive = false;

        } else if (DriverStation.isAutonomousEnabled()) {
            hubActive = true;

        } else if (!DriverStation.isTeleopEnabled()) {
            hubActive = false;

        } else {
            double matchTime = DriverStation.getMatchTime();
            String gameData = DriverStation.getGameSpecificMessage();

            if (gameData.isEmpty()) {
                hubActive = true;

            } else {

                switch (gameData.charAt(0)) {
                    case 'R' -> redInactiveFirst = true;
                    case 'B' -> redInactiveFirst = false;
                    default -> {
                        hubActive = true;
                        // Skip rest of logic
                        DogLog.log("Hub/Active", hubActive);
                        DogLog.log("Hub/Color", "Green");
                    }
                }

                boolean shift1Active =
                        switch (alliance.get()) {
                            case Red -> !redInactiveFirst;
                            case Blue -> redInactiveFirst;
                        };

                if (matchTime > 130) {
                    hubActive = true;
                } else if (matchTime > 105) {
                    hubActive = shift1Active;
                } else if (matchTime > 80) {
                    hubActive = !shift1Active;
                } else if (matchTime > 55) {
                    hubActive = shift1Active;
                } else if (matchTime > 30) {
                    hubActive = !shift1Active;
                } else {
                    hubActive = true;
                }
            }
        }
        DogLog.log("Hub/Active", hubActive);
    }
}
