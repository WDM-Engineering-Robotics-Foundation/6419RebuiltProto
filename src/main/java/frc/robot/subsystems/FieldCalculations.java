package frc.robot.subsystems;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructPublisher;
import edu.wpi.first.units.Units;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.Constants;

public class FieldCalculations {

    private static Translation2d hubTranslation = Translation2d.kZero;

    private static Translation2d adjustedHubTranslation = Translation2d.kZero;

    private static final NetworkTableInstance inst = NetworkTableInstance.getDefault();

    /* Robot swerve drive state */
    private static final NetworkTable driveStateTable = inst.getTable("DriveState");

    private static final StructPublisher<Translation2d> hubTranslationPub = driveStateTable.getStructTopic("Hub Translation", Translation2d.struct).publish();
    private static final StructPublisher<Translation2d> hubTranslationAdjPub = driveStateTable.getStructTopic("Hub Translation Adj", Translation2d.struct).publish();

    private static double deltaHubDistance = 0;

    private static double deltaRobotPos = 0;

    private static final double MIN_ADJ_DIST = Units.Inches.of(15).in(Units.Meters);
    
    public static void update() {

         Translation2d hubPos = 
                    DriverStation.getAlliance().orElse(Alliance.Blue).equals(Alliance.Blue) ?
                        Constants.FieldConstants.BLUE_HUB_POS :
                        Constants.FieldConstants.RED_HUB_POS;

            Translation2d robotPos = Subsystems.driveTrain().getState().Pose.getTranslation();
            
            hubTranslation = robotPos.minus(hubPos);

            double xDist = hubPos.getX() - robotPos.getX();
            double yDist = hubPos.getY() - robotPos.getY();

            double deltaX = Subsystems.driveTrain().getChassisSpeeds().vxMetersPerSecond;
            double deltaY = Subsystems.driveTrain().getChassisSpeeds().vyMetersPerSecond;

            adjustedHubTranslation = hubTranslation.plus(new Translation2d(deltaX, deltaY).times(0.5));
            if (adjustedHubTranslation.getNorm() < MIN_ADJ_DIST) {
                adjustedHubTranslation = adjustedHubTranslation.times(MIN_ADJ_DIST/adjustedHubTranslation.getNorm());
                System.out.println(adjustedHubTranslation.getNorm());
            }
            
            // This is the derivative of the distance between the hub and robot, assuming that the change in pos of the hub is 0.
            deltaHubDistance = 0.5 * Math.pow(xDist*xDist + yDist*yDist, -0.5) * (-2*xDist*deltaX - 2*yDist*deltaY);

            deltaRobotPos = Math.sqrt(deltaX*deltaX+deltaY*deltaY);

            hubTranslationPub.set(robotPos.minus(hubTranslation));
            hubTranslationAdjPub.set(robotPos.minus(adjustedHubTranslation));
    }

    public static Translation2d getHubTranslation() {
        return hubTranslation;
    }

    public static Translation2d getAdjustedHubTranslation() {
        return adjustedHubTranslation;
    }

    public static double getDeltaHubDistance() {
        return deltaHubDistance;
    }

    public static double getDeltaRobotPos() {
        return deltaRobotPos;
    }
}
