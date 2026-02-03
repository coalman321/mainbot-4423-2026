package frc.robot.subsystems.intake;


import com.marswars.mechanisms.RollerMech;
import com.marswars.subsystem.MwSubsystem;
import com.marswars.subsystem.SubsystemIoBase;

import edu.wpi.first.wpilibj.DutyCycle;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.OI;
import frc.robot.subsystems.intake.IntakeConstants.IntakeStates;

import java.lang.Thread.State;
import java.util.Arrays;
import java.util.List;

public class IntakeSubsystem extends MwSubsystem<IntakeStates, IntakeConstants> {
    private static IntakeSubsystem instance_ = null;

    public static IntakeSubsystem getInstance() {
        if (instance_ == null) {
            instance_ = new IntakeSubsystem();
        }
        return instance_;
    }

    public RollerMech Roller_;

    // log data

    public IntakeSubsystem() {
        super(IntakeStates.IDLE, new IntakeConstants());
        Roller_ =
                new RollerMech(
                        getSubsystemKey(),
                        List.of(CONSTANTS.INTAKE_MOTOR_CONFIG),
                        CONSTANTS.INTAKE_GEAR_RATIO);

    }

    public void handleStateTransitions(IntakeStates wanted) {
        system_state_ = wanted;
    }

    @Override
    public void updateLogic(double timestamp) {

        switch (system_state_) {
            default:
            case IDLE:
                Roller_.setTargetDutyCycle(0);
                break;
            case PICKUP:
                Roller_.setTargetDutyCycle(CONSTANTS.INTAKE_DUTY_CYCLE);
  
                break;
            case REVERSE:
                Roller_.setTargetDutyCycle(-CONSTANTS.INTAKE_DUTY_CYCLE);
                break;
        }
    }

    @Override
    public List<SubsystemIoBase> getIos() {
        return Arrays.asList(Roller_);
    }

    @Override
    public void reset() {
        system_state_ = IntakeStates.IDLE;
    }

    public double getRollerVelocity() {
        return Roller_.getCurrentVelocity();
    }
        public void togglePickup(){
        if(system_state_ == IntakeStates.PICKUP){
            setWantedState(IntakeStates.IDLE);
        }
        else{
            setWantedState(IntakeStates.PICKUP);
        }
    }
}
