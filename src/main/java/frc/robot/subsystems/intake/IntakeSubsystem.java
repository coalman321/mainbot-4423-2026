package frc.robot.subsystems.intake;

import com.marswars.mechanisms.ArmMech;
import com.marswars.mechanisms.RollerMech;
import com.marswars.subsystem.MwSubsystem;
import com.marswars.subsystem.SubsystemIoBase;
import frc.robot.subsystems.intake.IntakeConstants.IntakeStates;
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

    private ArmMech Arm_;
    private RollerMech Roller_;

    public IntakeSubsystem() {
        super(IntakeStates.IDLE, new IntakeConstants());
        Roller_ =
                new RollerMech(
                        getSubsystemKey(),
                        List.of(CONSTANTS.INTAKE_MOTOR_CONFIG),
                        CONSTANTS.INTAKE_GEAR_RATIO);
        Arm_ =
                new ArmMech(
                        getSubsystemKey(),
                        null,
                        CONSTANTS.INTAKE_GEAR_RATIO,
                        CONSTANTS.ARM_LENGTH,
                        CONSTANTS.ARM_MASS,
                        CONSTANTS.ARM_MIN_ANGLE,
                        CONSTANTS.ARM_MAX_ANGLE);
    }

    // @Override
    // public void handleStateTransition(ShooterStates wanted) {
    // }

    @Override
    public void updateLogic(double timestamp) {
        switch (system_state_) {
        }
        // Log Data
    }

    @Override
    public List<SubsystemIoBase> getIos() {
        return Arrays.asList(Roller_);
    }

    @Override
    public void reset() {
        system_state_ = IntakeStates.IDLE;
    }
}
