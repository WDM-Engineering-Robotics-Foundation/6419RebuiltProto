package frc.robot.subsystems;

import java.security.InvalidKeyException;

import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.generated.TunerConstants;

public class Subsystems {
    private static CommandSwerveDrivetrain driveTrain = null;
    private static IntakeSubsystem intake = null;
    private static VisionSubsystem vision = null;
    private static HopperSubsystem hopper = null;
    private static ShooterSubsystem shooter = null;

    public static void init() {
        driveTrain = TunerConstants.createDrivetrain();
        intake = new IntakeSubsystem();
        vision = new VisionSubsystem();
        hopper = new HopperSubsystem();
        shooter = new ShooterSubsystem();
    }

    public static CommandSwerveDrivetrain driveTrain() {
        throwIfNull("DriveTrain", driveTrain);
        return driveTrain;
    }

    public static IntakeSubsystem intake() {
        throwIfNull("Intake", intake);
        return intake;
    }

    public static VisionSubsystem vision() {
        throwIfNull("Vision", vision);
        return vision;
    }

    public static HopperSubsystem hopper() {
        throwIfNull("Hopper", hopper);
        return hopper;
    }

    public static ShooterSubsystem shooter() {
        throwIfNull("Shooter", shooter);
        return shooter;
    }

    private static void throwIfNull(String name, Object obj) {
        if (obj == null) throw new IllegalArgumentException("Subsystem: " + name + " accessed before init()");
    }

}
