package frc.robot.swerve;

import com.studica.frc.AHRS;
import com.studica.frc.AHRS.NavXComType;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveDriveOdometry;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.util.sendable.Sendable;
import edu.wpi.first.util.sendable.SendableBuilder;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.SPI;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.DriveConstants;

public class Drivetrain extends SubsystemBase {

    //INSTANTIATE THE FOUR SWERVE MODULES WITH THEIR PARAMETERS 
    
    private final SwerveModule frontLeft = new SwerveModule(
            DriveConstants.kFrontLeftDriveMotorPort,
            DriveConstants.kFrontLeftTurningMotorPort,
            DriveConstants.kFrontLeftDriveEncoderReversed,
            DriveConstants.kFrontLeftTurningEncoderReversed,
            DriveConstants.kFrontLeftDriveAbsoluteEncoderPort,
            DriveConstants.kFrontLeftDriveAbsoluteEncoderOffsetRad,
            DriveConstants.kFrontLeftDriveAbsoluteEncoderReversed);

    private final SwerveModule frontRight = new SwerveModule(
            DriveConstants.kFrontRightDriveMotorPort,
            DriveConstants.kFrontRightTurningMotorPort,
            DriveConstants.kFrontRightDriveEncoderReversed,
            DriveConstants.kFrontRightTurningEncoderReversed,
            DriveConstants.kFrontRightDriveAbsoluteEncoderPort,
            DriveConstants.kFrontRightDriveAbsoluteEncoderOffsetRad,
            DriveConstants.kFrontRightDriveAbsoluteEncoderReversed);

    private final SwerveModule backLeft = new SwerveModule(
            DriveConstants.kBackLeftDriveMotorPort,
            DriveConstants.kBackLeftTurningMotorPort,
            DriveConstants.kBackLeftDriveEncoderReversed,
            DriveConstants.kBackLeftTurningEncoderReversed,
            DriveConstants.kBackLeftDriveAbsoluteEncoderPort,
            DriveConstants.kBackLeftDriveAbsoluteEncoderOffsetRad,
            DriveConstants.kBackLeftDriveAbsoluteEncoderReversed);

    private final SwerveModule backRight = new SwerveModule(
            DriveConstants.kBackRightDriveMotorPort,
            DriveConstants.kBackRightTurningMotorPort,
            DriveConstants.kBackRightDriveEncoderReversed,
            DriveConstants.kBackRightTurningEncoderReversed,
            DriveConstants.kBackRightDriveAbsoluteEncoderPort,
            DriveConstants.kBackRightDriveAbsoluteEncoderOffsetRad,
            DriveConstants.kBackRightDriveAbsoluteEncoderReversed);

    //Create Gyroscope
    private final AHRS gyro = new AHRS(NavXComType.kMXP_SPI);
    private final SwerveDriveOdometry odometer = new SwerveDriveOdometry(DriveConstants.kDriveKinematics, new Rotation2d(0), 
    new SwerveModulePosition[]{
        frontLeft.getPosition(),
        frontRight.getPosition(),
        backLeft.getPosition(),
        backRight.getPosition()
    }
    );

    // --- Added for Elastic & Simulation ---
    private final Field2d field = new Field2d();
    private double simYawDeg = 0.0;
    private final double[] simWheelDistances = new double[4];
    private SwerveModuleState[] simDesiredStates = new SwerveModuleState[]{
        new SwerveModuleState(),
        new SwerveModuleState(),
        new SwerveModuleState(),
        new SwerveModuleState()
    };
    private final SwerveDriveOdometry simOdometer = new SwerveDriveOdometry(
        DriveConstants.kDriveKinematics,
        new Rotation2d(0),
        new SwerveModulePosition[]{
            new SwerveModulePosition(),
            new SwerveModulePosition(),
            new SwerveModulePosition(),
            new SwerveModulePosition()
        }
    );

    //Zero the heading upon robot startup. We don't want the gyro to reset while it's calibrating, so we add a short delay.
    public Drivetrain() {
        new Thread(() -> {
            try {
                Thread.sleep(3000);
                zeroHeading();
            } catch (Exception e) {
            }
        }).start();

        // --- Added for Elastic & Simulation ---
        SmartDashboard.putData("Field", field);
        SmartDashboard.putData("SwerveDrive", new Sendable() {
            @Override
            public void initSendable(SendableBuilder builder) {
                builder.setSmartDashboardType("SwerveDrive");
                builder.addDoubleProperty("Front Left Angle", () -> simDesiredStates[0].angle.getDegrees(), null);
                builder.addDoubleProperty("Front Left Velocity", () -> simDesiredStates[0].speedMetersPerSecond, null);
                builder.addDoubleProperty("Front Right Angle", () -> simDesiredStates[1].angle.getDegrees(), null);
                builder.addDoubleProperty("Front Right Velocity", () -> simDesiredStates[1].speedMetersPerSecond, null);
                builder.addDoubleProperty("Back Left Angle", () -> simDesiredStates[2].angle.getDegrees(), null);
                builder.addDoubleProperty("Back Left Velocity", () -> simDesiredStates[2].speedMetersPerSecond, null);
                builder.addDoubleProperty("Back Right Angle", () -> simDesiredStates[3].angle.getDegrees(), null);
                builder.addDoubleProperty("Back Right Velocity", () -> simDesiredStates[3].speedMetersPerSecond, null);
                builder.addDoubleProperty("Robot Angle", () -> RobotBase.isSimulation() ? Math.IEEEremainder(simYawDeg, 360) : getHeading(), null);
            }
        });
    }

    //A function to reset the gyro's heading. Intended to be called everytime the robot boots up to set the forward direction of the field.
    public void zeroHeading(){
        gyro.reset();
        simYawDeg = 0.0;
    }

    //Returns the gyro's heading clamped as a value between -180 and 180. 
    //Normally, the gyro angle is continuous, so 3 full rotations means the gyro's heading is 1080. That's not helpful, so we clamp it.
    public double getHeading(){
        if (RobotBase.isSimulation()) {
            return Math.IEEEremainder(simYawDeg, 360);
        }
        return Math.IEEEremainder(gyro.getAngle(), 360); 
    }

    //Often we'd need the gyro's heading as a rotation2d, so we have a method for that as well.
    public Rotation2d getRotation2d(){
        return Rotation2d.fromDegrees(getHeading());
    }

    public Pose2d getPose2d(){
        return odometer.getPoseMeters();
    }

    public void resetOdometry(Pose2d pose){
        odometer.resetPosition(
            getRotation2d(), 
            getModulePositions(),
            getPose2d() 
        );
    }

    //Drive :D
    public void setModuleStates(SwerveModuleState[] desiredStates) {
        //Proportionally decrease wheel speeds under the limit so they're all achievable and proportions of speeds aren't lost.
        SwerveDriveKinematics.desaturateWheelSpeeds(desiredStates, DriveConstants.kPhysicalMaxSpeedMetersPerSecond);
        simDesiredStates = new SwerveModuleState[]{
            new SwerveModuleState(desiredStates[0].speedMetersPerSecond, desiredStates[0].angle),
            new SwerveModuleState(desiredStates[1].speedMetersPerSecond, desiredStates[1].angle),
            new SwerveModuleState(desiredStates[2].speedMetersPerSecond, desiredStates[2].angle),
            new SwerveModuleState(desiredStates[3].speedMetersPerSecond, desiredStates[3].angle)
        };
        //Set module states. 
        frontLeft.setDesiredState(desiredStates[0]);
        frontRight.setDesiredState(desiredStates[1]);
        backLeft.setDesiredState(desiredStates[2]);
        backRight.setDesiredState(desiredStates[3]);
    }

    //Stop modules with the stop method from SwerveModule.java
    public void stopModules(){ 
        simDesiredStates = new SwerveModuleState[]{
            new SwerveModuleState(0, simDesiredStates[0].angle),
            new SwerveModuleState(0, simDesiredStates[1].angle),
            new SwerveModuleState(0, simDesiredStates[2].angle),
            new SwerveModuleState(0, simDesiredStates[3].angle)
        };
        frontLeft.stop();
        frontRight.stop();
        backLeft.stop();
        backRight.stop();
    }
    

    // Helper method to get all module positions
    private SwerveModulePosition[] getModulePositions() {
        return new SwerveModulePosition[]{
            frontLeft.getPosition(),
            frontRight.getPosition(),
            backLeft.getPosition(),
            backRight.getPosition()
        };
    }

    @Override
    public void periodic(){
        odometer.update(getRotation2d(), getModulePositions());
        SmartDashboard.putNumber("Robot Heading", getHeading());

        if (RobotBase.isSimulation()) {
            field.setRobotPose(simOdometer.getPoseMeters());
            SmartDashboard.putString("Robot Location", simOdometer.getPoseMeters().getTranslation().toString());
        } else {
            field.setRobotPose(getPose2d());
            SmartDashboard.putString("Robot Location", getPose2d().getTranslation().toString());

        }
    }

    @Override
    public void simulationPeriodic() {
        ChassisSpeeds chassisSpeeds = DriveConstants.kDriveKinematics.toChassisSpeeds(simDesiredStates);
        simYawDeg += Math.toDegrees(chassisSpeeds.omegaRadiansPerSecond) * 0.02;
        for (int i = 0; i < 4; i++) {
            simWheelDistances[i] += simDesiredStates[i].speedMetersPerSecond * 0.02;
        }
        simOdometer.update(
            Rotation2d.fromDegrees(Math.IEEEremainder(simYawDeg, 360)),
            new SwerveModulePosition[]{
                new SwerveModulePosition(simWheelDistances[0], simDesiredStates[0].angle),
                new SwerveModulePosition(simWheelDistances[1], simDesiredStates[1].angle),
                new SwerveModulePosition(simWheelDistances[2], simDesiredStates[2].angle),
                new SwerveModulePosition(simWheelDistances[3], simDesiredStates[3].angle)
            }
        );
    }
    
}