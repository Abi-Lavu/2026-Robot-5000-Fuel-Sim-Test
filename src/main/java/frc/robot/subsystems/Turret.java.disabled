package frc.robot.subsystems;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.revrobotics.RelativeEncoder;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;

public class turret extends SubsystemBase{
    private final TalonFX turretMotor = new TalonFX(0);
    private final RelativeEncoder encoder = turretMotor.getRelativeEncoder();
    
    private static final double kMinAngle = Constants.OperatorConstants.TurretConstants.kMinAngle;
    private static final double kMaxAngle = Constants.OperatorConstants.TurretConstants.kMaxAngle;
    private static final double kGearRatio = Constants.OperatorConstants.TurretConstants.kGearRatio;

    private double targetAngle = 0.0;

    public enum WantedState {
        IDLE,
        MOVING_TO_ANGLE,
        AT_ANGLE
    }
    public enum CurrentState {
        IDLE,
        MOVING_TO_ANGLE,
        AT_ANGLE
    }
    private WantedState wantedState = WantedState.IDLE;
    private CurrentState currentState = CurrentState.IDLE;

    public Turret(){
        TalonFXConfiguration config = new TalonFXConfiguration();
        config.Slot0.kP = 1.0;
        config.Slot0.kI = 0.0;
        config.Slot0.kD = 0.0;

        config.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        turretMotor.getConfigurator().apply(config);   

    }
    public void periodic(){
        handleStates();
        applyStates();
    }
    public void handleStates(){
        switch(wantedState){
            case IDLE:
                currentState = CurrentState.IDLE;
                break;
            case MOVING_TO_ANGLE:
                currentState = CurrentState.MOVING_TO_ANGLE;
                break;
            case AT_ANGLE:
                currentState = CurrentState.AT_ANGLE;
                break;
        }
    }
    public void applyStates(){
        switch(currentState){
            case IDLE:
                turretMotor.set(0);
                break;
            case MOVING_TO_ANGLE:
                double currentAngle = getCurrentAngle();
                double error = targetAngle - currentAngle;
                double output = calculateOutput(error);
                turretMotor.set(output);
                break;
            case AT_ANGLE:

        }
}
    public double getCurrentAngle(){
        double position = turretMotor.getPosition().getValueAsDouble();
        double angle = (position / kGearRatio) * 360.0;
        return angle;
    }
    public double calculateOutput(double error){
        double kP = 1.0;
        return kP * error;
    }
    public void setTargetAngle(double angle){
        targetAngle = Math.max(kMinAngle, Math.min(kMaxAngle, angle));
        wantedState = WantedState.MOVING_TO_ANGLE;
    }
    // 

    public void atTarget() {
        if (targetAngle - 3 > getCurrentAngle() || targetAngle + 3 < getCurrentAngle()) {
            wantedState = WantedState.AT_ANGLE;
        }
    }
}