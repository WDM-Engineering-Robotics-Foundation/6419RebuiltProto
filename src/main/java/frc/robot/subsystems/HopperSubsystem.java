package frc.robot.subsystems;

import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

import static frc.robot.Constants.HopperConstants;

public class HopperSubsystem extends SubsystemBase {

    private final TalonFX agitatorMotor;

    private final TalonFX feederMotor;

    public HopperSubsystem() {
        

        feederMotor = new TalonFX(HopperConstants.FEEDER_MOTOR_ID); {
            MotorOutputConfigs outConfig = new MotorOutputConfigs();
            outConfig.Inverted = HopperConstants.FEEDER_REVERSED ? InvertedValue.Clockwise_Positive : InvertedValue.CounterClockwise_Positive;
            feederMotor.getConfigurator().apply(outConfig);
        }

        agitatorMotor = new TalonFX(HopperConstants.AGITATOR_MOTOR_ID); {
            MotorOutputConfigs outConfig = new MotorOutputConfigs();
            outConfig.Inverted = HopperConstants.SPIN_REVERSED ? InvertedValue.Clockwise_Positive : InvertedValue.CounterClockwise_Positive;
            agitatorMotor.getConfigurator().apply(outConfig);
        }
        setDefaultCommand(Commands.run(()->{
            agitatorMotor.set(HopperConstants.SPIN_OFF_DUTY_CYCLE);
            feederMotor.set(HopperConstants.FEED_OFF_DUTY_CYCLE);
        }, this));
    }

    public Command spinHopper(boolean feedOut) {
        return Commands.run(()->{
            agitatorMotor.set(HopperConstants.SPIN_ON_DUTY_CYCLE * (feedOut ? 1 : -1));
            feederMotor.set(HopperConstants.FEED_ON_DUTY_CYCLE * (feedOut ? 1 : -1));
        }, this);
    }
    
}
