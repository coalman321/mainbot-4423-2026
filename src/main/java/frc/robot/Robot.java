// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import com.marswars.auto.Auto;
import com.marswars.auto.AutoManager;
import com.marswars.geometry.AllianceFlipUtil;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.autos.CenterScoreDepot;
import frc.robot.autos.CenterScoreDepotClimb;
import frc.robot.autos.CenterScoreOutpostClimb;
import frc.robot.autos.LeftScoreDepot;
import frc.robot.autos.LeftScoreDepotClimb;
import frc.robot.autos.LeftScoreMiddlePass;
import frc.robot.autos.LeftScoreMiddleScoreClimb;
import frc.robot.autos.LeftScoreOutpost;
import frc.robot.autos.LeftScoreOutpostClimb;
import frc.robot.autos.RightScoreDepot;
import frc.robot.autos.RightScoreDepotClimb;
import frc.robot.autos.RightScoreOutpost;
import frc.robot.autos.RightScoreOutpostClimb;
import frc.robot.autos.RightScoreOutpostDepotClimb;
import frc.robot.autos.Shoot;
import frc.robot.lib2026.FieldConstants;
import frc.robot.lib2026.FieldRegions;
import frc.robot.subsystems.Jiggler.JigglerConstants.JigglerStates;
import frc.robot.subsystems.Jiggler.JigglerSubsystem;
import frc.robot.subsystems.Pickup.PickupConstants.PickupStates;
import frc.robot.subsystems.Pickup.PickupSubsystem;
import frc.robot.subsystems.climber.ClimberConstants.ClimberStates;
import frc.robot.subsystems.climber.ClimberSubsystem;
import frc.robot.subsystems.shooter.ShooterConstants.ShooterStates;
import frc.robot.subsystems.shooter.ShooterSubsystem;
import frc.robot.subsystems.swerve.SwerveConstants;
import frc.robot.subsystems.swerve.SwerveConstants.SwerveStates;
import frc.robot.subsystems.swerve.SwerveSubsystem;
import java.util.Optional;

public class Robot extends TimedRobot {

    private Alliance alliance_ = Alliance.Blue; // Current alliance, used to set driver perspective
    private RobotContainer robot_container_;

    public Robot() {
        // Load the subsystems
        robot_container_ = RobotContainer.getInstance();

        ShooterSubsystem.getInstance().completeBind();
        // Configure External Interfaces
        OI.configureBindings();
        //AutoManager.getInstance().registerAutos(new LeftScoreDepot());
        //AutoManager.getInstance().registerAutos(new CenterScoreDepot());
        AutoManager.getInstance().registerAutos(new RightScoreOutpost());
        AutoManager.getInstance().registerAutos(new RightScoreOutpostClimb());
        //AutoManager.getInstance().registerAutos(new LeftScoreDepotClimb());
        //AutoManager.getInstance().registerAutos(new RightScoreDepotClimb());
        //AutoManager.getInstance().registerAutos(new RightScoreDepot());
        //AutoManager.getInstance().registerAutos(new CenterScoreDepotClimb());
        AutoManager.getInstance().registerAutos(new CenterScoreOutpostClimb());
        AutoManager.getInstance().registerAutos(new LeftScoreMiddlePass());
        AutoManager.getInstance().registerAutos(new LeftScoreOutpostClimb());
        AutoManager.getInstance().registerAutos(new LeftScoreOutpost());
        AutoManager.getInstance().registerAutos(new RightScoreOutpostDepotClimb());
        AutoManager.getInstance().registerAutos(new LeftScoreMiddleScoreClimb());
        // AutoManager.getInstance().registerAutos(new Shoot());

        AllianceFlipUtil.configureFieldGeometry(
                FieldConstants.FIELD_SYMMETRY_TYPE, FieldConstants.FIELD_CENTER);
    }

    @Override
    public void robotInit() {}

    @Override
    public void robotPeriodic() {
        // Call the scheduler so that commands work for buttons
        CommandScheduler.getInstance().run();

        // run the main robot loop for each subsystem
        robot_container_.doControlLoop();
        OI.isHubActive();
    }

    @Override
    public void disabledInit() {}

    @Override
    public void disabledPeriodic() {
        Optional<Alliance> alliance = DriverStation.getAlliance();
        if (alliance.isPresent()) {

            if (alliance.get() != alliance_) {
                alliance_ = alliance.get();
                SwerveSubsystem.getInstance()
                        .setOperatorForwardDirection(
                                alliance_ == Alliance.Blue
                                        ? SwerveConstants.OperatorPerspective.BLUE_ALLIANCE
                                        : SwerveConstants.OperatorPerspective.RED_ALLIANCE);
                FieldRegions.flipRegions();
                ShooterSubsystem.getInstance().flipScoringTargets();
            }
        }
    }

    @Override
    public void autonomousInit() {
        Auto selected_auto = AutoManager.getInstance().getSelectedAuto();
        CommandScheduler.getInstance().schedule(selected_auto);
        ClimberSubsystem.getInstance().setWantedState(ClimberStates.READY);
    }

    @Override
    public void autonomousPeriodic() {}

    @Override
    public void autonomousExit() {}

    @Override
    public void teleopInit() {
        CommandScheduler.getInstance().cancelAll();
        SwerveSubsystem.getInstance().setWantedState(SwerveStates.FIELD_CENTRIC);
        PickupSubsystem.getInstance().setWantedState(PickupStates.IDLE);
        ShooterSubsystem.getInstance().setWantedState(ShooterStates.IDLE);
        JigglerSubsystem.getInstance().setWantedState(JigglerStates.IDLE);
    }

    @Override
    public void teleopPeriodic() {}

    @Override
    public void testInit() {
        CommandScheduler.getInstance().cancelAll();
        ShooterSubsystem.getInstance().setWantedState(ShooterStates.PROFILE);
        ClimberSubsystem.getInstance().setWantedState(ClimberStates.PROFILE);
        PickupSubsystem.getInstance().setWantedState(PickupStates.PROFILE);
    }

    @Override
    public void testPeriodic() {}

    @Override
    public void testExit() {}

    @Override
    public void simulationInit() {}

    @Override
    public void simulationPeriodic() {}
}
