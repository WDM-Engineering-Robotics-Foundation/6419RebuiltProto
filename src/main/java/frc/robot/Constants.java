package frc.robot;

import com.ctre.phoenix6.configs.Slot0Configs;

import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.units.Units;

public class Constants {

    public static final class CameraConstants {

        public static final Transform3d FRONT_CAM_TRANSFORM = new Transform3d(
                Units.Inches.of(15-6), 
                Units.Inches.of(11.625-15),
                Units.Inches.of(22.25),
                Rotation3d.kZero
        );

        public static final String FRONT_CAM_NAME = "Front_Camera";


    }    
    public static final class IntakeConstants {

        public static final int MOTOR_ID = 15;

        public static final double ON_DUTY_CYCLE = 0.425;
        public static final double OFF_DUTY_CYCLE = 0.0;

        public static final boolean REVERSED = true;

    }

    public static final class HopperConstants {

        public static final int AGITATOR_MOTOR_ID = 16;

        public static final int FEEDER_MOTOR_ID = 19;

        public static final double SPIN_ON_DUTY_CYCLE = 0.9;
        public static final double SPIN_OFF_DUTY_CYCLE = 0.0;

        public static final double FEED_ON_DUTY_CYCLE = 0.9;
        public static final double FEED_OFF_DUTY_CYCLE = 0.0;

        public static final boolean SPIN_REVERSED = false;

        public static final boolean FEEDER_REVERSED = true;

    }

    public static final class ShooterConstants {

        public static final int LEFT_SHOOTER_MOTOR_ID = 17;
        public static final int RIGHT_SHOOTER_MOTOR_ID = 18;

        public static final boolean LEFT_SHOOTER_REVERSED = false;
        public static final boolean RIGHT_SHOOTER_REVERSED = true;

        public static final double SHOOTER_DUTY_CYCLE = 0.75;

        public static final double SHOOTER_VELO = 70;

        public static final Slot0Configs SHOOTER_PID = new Slot0Configs()
            .withKP(0.8);
    }

    public static final class FieldConstants {

        public static final Translation2d BLUE_HUB_POS = new Translation2d(
            Units.Meters.of(4.625),
            Units.Meters.of(4.025)
        );

        public static final Translation2d RED_HUB_POS = new Translation2d(
            Units.Meters.of(11.91),
            Units.Meters.of(4.025)
        );


    }
}
