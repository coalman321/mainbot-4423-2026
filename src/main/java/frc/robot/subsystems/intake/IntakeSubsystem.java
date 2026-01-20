package frc.robot.subsystems.intake;

import com.marswars.mechanisms.ArmMech;
import com.marswars.mechanisms.RollerMech;
import com.marswars.subsystem.MwSubsystem;
import com.marswars.subsystem.SubsystemIoBase;
import dev.doglog.DogLog;
import dev.doglog.DogLog;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.units.measure.Temperature;
import frc.robot.subsystems.intake.IntakeConstants.IntakeStates;
import java.util.Arrays;
import java.util.List;

import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.hardware.TalonFX;



public class IntakeSubsystem extends MwSubsystem<IntakeStates, IntakeConstants> {
    private static IntakeSubsystem instance_ = null;


    TalonFX roller_motor = new TalonFX(1); //NEEDS TO BE CHANGED TO ID
    TalonFX arm_motor = new TalonFX(1); //NEEDS TO BE CHANGED TO ID



    public static IntakeSubsystem getInstance() {
        if (instance_ == null) {
            instance_ = new IntakeSubsystem();
        }
        return instance_;
    }

    private ArmMech Arm_;
    private RollerMech Roller_;

    //log data


    public IntakeSubsystem() {
        super(IntakeStates.IDLE, new IntakeConstants());
        Roller_ =
                new RollerMech(
                        getSubsystemKey(),
                        List.of(CONSTANTS.INTAKE_MOTOR_CONFIG),
                        CONSTANTS.INTAKE_GEAR_RATIO);
                        roller_motor.getVelocity();
                        
        Arm_ =
                new ArmMech(
                        getSubsystemKey(),
                        null,
                        CONSTANTS.INTAKE_GEAR_RATIO,
                        CONSTANTS.ARM_LENGTH,
                        CONSTANTS.ARM_MASS,
                        CONSTANTS.ARM_MIN_ANGLE,
                        CONSTANTS.ARM_MAX_ANGLE);
                        arm_motor.getPosition();


    }

    // @Override
    // public void handleStateTransition(ShooterStates wanted) {
    // }

    @Override
    public void updateLogic(double timestamp) {
        switch (system_state_) {
            case DEPLOY:
            Arm_.setCurrentPosition(CONSTANTS.ARM_PICKUP_POSITION);
            Roller_.setTargetDutyCycle(CONSTANTS.INTAKE_DUTY_CYCLE);
            case RETRACT:
            Arm_.setTargetPosition(CONSTANTS.ARM_RETRACT_POSITION);
            Roller_.setTargetDutyCycle(0);
            default:
            case IDLE:
            Arm_.setTargetDutyCycle(0);
            Roller_.setTargetDutyCycle(0);
            case PICKUP:
            Roller_.setTargetDutyCycle(CONSTANTS.INTAKE_DUTY_CYCLE);
            Arm_.setTargetDutyCycle(0);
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
    public double getArmPosition(){
        return Arm_.getCurrentPosition();
    }
    public double getRollerVelocity(){
        return Roller_.getCurrentVelocity();
    }
    public StatusSignal<Temperature> getRollerMotorTemp(){
        return roller_motor.getDeviceTemp();
    }
    public StatusSignal<Temperature> getArmMotorTemp(){
        return arm_motor.getDeviceTemp();
    }
}
