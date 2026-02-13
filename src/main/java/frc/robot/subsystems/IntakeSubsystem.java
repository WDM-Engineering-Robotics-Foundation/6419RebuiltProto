package frc.robot.subsystems;

import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

import static frc.robot.Constants.IntakeConstants;

public class IntakeSubsystem extends SubsystemBase {
    
    private final TalonFX intakeMotor;

    public IntakeSubsystem() {
        intakeMotor = new TalonFX(IntakeConstants.MOTOR_ID);
        MotorOutputConfigs outConfig = new MotorOutputConfigs();
        outConfig.Inverted = IntakeConstants.REVERSED ? InvertedValue.Clockwise_Positive : InvertedValue.CounterClockwise_Positive;
        setDefaultCommand(Commands.run(()->intakeMotor.set(IntakeConstants.OFF_DUTY_CYCLE), this));
    }

    public Command runIntake(boolean inverse) {
        return Commands.run(()->{
            intakeMotor.set(inverse ? IntakeConstants.ON_DUTY_CYCLE : -IntakeConstants.ON_DUTY_CYCLE);
        }, this);
    }
    
}
