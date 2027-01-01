package frc.robot.commands;

import java.util.function.Supplier;

import edu.wpi.first.math.filter.SlewRateLimiter;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants.DriveConstants;
import frc.robot.Constants.OIConstants;
import frc.robot.swerve.Drivetrain;

public class SwerveJoystickCommand extends Command{

    public Drivetrain swerveSubsystem;
    private final Supplier<Double> xSpeedFunction, ySpeedFunction, turningSpeedFunction;
    private final Supplier<Boolean> fieldOrientedFunction;

    private final SlewRateLimiter xLimiter, yLimiter, turningLimiter;

//We want swerve to be controlled with with a driving joystick, a turning joystick, and a button that toggles field-oriented drive.
//So, our command will take in five parameters: 
//Our swerve subsystem object a double supplier for the driving speeds, turning speed, and a boolean for field-oriented.
    public SwerveJoystickCommand(
        Drivetrain swerveSubsystem,
        Supplier<Double> xSpeedFunction,
        Supplier<Double> ySpeedFunction,
        Supplier<Double> turningSpeedFunction,
        Supplier<Boolean> fieldOrientedFunction
    ){
        this.swerveSubsystem = swerveSubsystem;
        this.xSpeedFunction = xSpeedFunction;
        this.ySpeedFunction = ySpeedFunction;
        this.turningSpeedFunction = turningSpeedFunction;
        this.fieldOrientedFunction = fieldOrientedFunction;

        xLimiter = new SlewRateLimiter(3);
        yLimiter = new SlewRateLimiter(3);
        turningLimiter = new SlewRateLimiter(3);

        addRequirements(swerveSubsystem);
    }

    @Override
    //This method runs one time when the command starts. We don't need to put anything here, but its useful for other subsystems.
    public void initialize(){
    }

    @Override
    //This periodic method runs every 20ms for the entire duration that the command is being used.
    public void execute(){
        //Get joystick inputs continuously
        double xSpeed = xSpeedFunction.get();
        double ySpeed = ySpeedFunction.get();
        double turningSpeed = turningSpeedFunction.get();

        //Apply deadbands. This is to ignore small joystick inputs that can make movement jittery. 
        //If the absolute speed value is greater than the deadband, leave it be, else set the speed to 0
        xSpeed = Math.abs(xSpeed) > OIConstants.kDeadband ? xSpeed : 0.0;
        ySpeed = Math.abs(ySpeed) > OIConstants.kDeadband ? ySpeed : 0.0;
        turningSpeed = Math.abs(turningSpeed) > OIConstants.kDeadband ? turningSpeed : 0.0;

        //Apply slew rate limiters which limit acceleration to make movement smooooooth.
        xSpeed = xLimiter.calculate(xSpeed) * DriveConstants.kTeleDriveMaxSpeedMetersPerSecond; // Scale xSpeed from -1 to 1 joystick value to a m/s value.
        ySpeed = yLimiter.calculate(ySpeed) * DriveConstants.kTeleDriveMaxSpeedMetersPerSecond;
        turningSpeed = turningLimiter.calculate(turningSpeed) * Math.toRadians(DriveConstants.kTeleDriveMaxAngularSpeedDegreesPerSecond);
        
        //Use three speeds and gyro heading to construct a ChassisSpeeds object, which represents the speed of a robot chassis.
        ChassisSpeeds chassisSpeeds;
        if(fieldOrientedFunction.get()){ //Construct them according to whether or not the driver wants field oriented control.
            chassisSpeeds = ChassisSpeeds.fromFieldRelativeSpeeds(xSpeed, ySpeed, turningSpeed, swerveSubsystem.getRotation2d());
        } else {
            chassisSpeeds = new ChassisSpeeds(xSpeed, ySpeed, turningSpeed);
        }

        //Converts chassis speeds to module states that we can actually use to drive the robot.
        SwerveModuleState[] moduleStates = DriveConstants.kDriveKinematics.toSwerveModuleStates(chassisSpeeds);
        
        //Set the module states to each of the wheels.
        swerveSubsystem.setModuleStates(moduleStates);
    }

    @Override
    //This method runs upon the command being ended
    public void end(boolean interrupted){
        swerveSubsystem.stopModules();
    }

    @Override
    public boolean isFinished(){
        return false;
    }
    
}
