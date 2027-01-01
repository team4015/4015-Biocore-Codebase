package frc.robot.swerve;

import edu.wpi.first.wpilibj.AnalogInput;
import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkMaxConfig;

import frc.robot.Constants.DriveConstants;
import frc.robot.Constants.ModuleConstants;

import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj.RobotController;

public class SwerveModule {

    //Initialize the necessary components in a single swerve module.
    private final SparkMax driveMotor; //I hope you know what motors are
    private final SparkMax turningMotor;

    private final RelativeEncoder driveEncoder; //Encoders (in this case) track the position and DRIVE velocity of the module
    private final RelativeEncoder turningEncoder; //Encoders (in this case) track the position and ANGULAR velocity of the module

    private final AnalogInput absoluteEncoder; //The absolute encoder always tracks the rotation of the module and does not lose its data upon robot shutdown
    private final boolean absoluteEncoderReversed; //Whether or not the abs-encoder value increases clockwise or CCW.
    private final double absoluteEncoderOffsetDeg; //Each absolute encoder has an offset value that, when subtracted from the initial encoder reading, gives the CORRECT encoder value.

    //These objects help set up the motors and encoders to our liking
    SparkMaxConfig driveConfig = new SparkMaxConfig(); 
    SparkMaxConfig turningConfig = new SparkMaxConfig();


    PIDController turningPIDController;



    public SwerveModule(
        int driveMotorID,
        int turningMotorID,
        boolean driveMotorReversed,
        boolean turningMotorReversed,
        int absoluteEncoderID,
        double absoluteEncoderOffsetDeg,
        boolean absoluteEncoderReversed
    ){
        //DRIVE MOTOR CONFIG
        driveMotor = new SparkMax(driveMotorID, MotorType.kBrushless);

        //Set drive motor's inversion state and set it to brake mode (brakes when there's no input)
        driveConfig
            .inverted(driveMotorReversed)
            .idleMode(IdleMode.kBrake);

        

        //TURNING MOTOR CONFIG
        turningMotor = new SparkMax(turningMotorID, MotorType.kBrushless);

        //Set turning motor's inversion state and set it to brake mode (brakes when there's no input)
        turningConfig
            .inverted(turningMotorReversed)
            .idleMode(IdleMode.kBrake);
        

        //ENCODER CONFIGS
        
        //Get encoder data from the motor controllers
        driveEncoder = driveMotor.getEncoder();
        turningEncoder = turningMotor.getEncoder();

        //Set the conversion factors for position and velocity so we can measure the bot's position in meters and its speed in m/s.
        //Also, set the period at which we measure velocity and the amount of samples for calculating the average velocity (1, 2, 4, or 8)
        driveConfig.encoder
            .positionConversionFactor(ModuleConstants.kDriveEncoderRot2Meter)
            .velocityConversionFactor(ModuleConstants.kDriveEncoderRPM2MeterPerSec)
            .uvwMeasurementPeriod(16)
            .uvwAverageDepth(2);

        //Set the conversion factors for position and velocity so we can measure the wheel rotation in degrees and its speed in deg/s.
        //Also, set the period at which we measure velocity and the amount of samples for calculating the average velocity (1, 2, 4, or 8)
        turningConfig.encoder
            .positionConversionFactor(ModuleConstants.kTurningEncoderRot2Deg)
            .velocityConversionFactor(ModuleConstants.kTurningEncoderRPM2DegPerSec)
            .uvwMeasurementPeriod(16)
            .uvwAverageDepth(2);

        //Apply all our modifications to the drive and turning motors. 
        //It is important that we call this AFTER we set everything, or else some modifications won't be set to the motors.
        driveMotor.configure(driveConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
        turningMotor.configure(turningConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);


        //ABSOLUTE ENCODER CONFIG
        absoluteEncoder = new AnalogInput(absoluteEncoderID); 
        this.absoluteEncoderOffsetDeg = absoluteEncoderOffsetDeg;
        this.absoluteEncoderReversed = absoluteEncoderReversed;


        //Create a PIDController (makes turning smoooooth) and tell our controller that our system is circular,
        //0 and 360 degrees are the same point (connected), so the wheel can continue turning and doesnt have to stop at that point and turn the other way
        turningPIDController = new PIDController(ModuleConstants.kPTurning, ModuleConstants.kITurning, ModuleConstants.kDTurning);
        turningPIDController.enableContinuousInput(0, 360);

        resetEncoders(); 
    }

    //METHODS TO GET THE AFOREMENTIONED SPARKMAX ENCODER VALUES

     /**
     * Returns drive wheel position in meters.
     *
     * @return drive distance in meters
     */
    public double getDrivePosition() {
        return driveEncoder.getPosition();
    }

    /**
     * Returns module steering angle in degrees.
     *
     * @return steering angle in degrees
     */
    public double getTurningPosition() {
        return turningEncoder.getPosition();
    }
    

    /**
     * Returns drive velocity in meters per second.
     *
     * @return drive velocity in meters per second
     */
    public double getDriveVelocity() {
        return driveEncoder.getVelocity();
    }

    /**
     * Returns steering velocity in degrees per second.
     *
     * @return steering velocity in degrees per second
     */
    public double getTurningVelocity() {
        return turningEncoder.getVelocity();
    }

    //Get the absolute encoder in degrees
    public double getAbsoluteEncoderDegrees() {
        //Dividing the absolute encoder's voltage by the voltage we supply it gives us the percentage of a full rotation of the module's wheel.
        double angle = absoluteEncoder.getVoltage() / RobotController.getVoltage5V();
        angle *= 360; //Multiply the angle by 360 to get degrees, 
        if(absoluteEncoderReversed){angle = 360 - angle;}//multiply the value by 1 if it's reversed,
        angle -= absoluteEncoderOffsetDeg; //then subtract the offset from it to get the actual angle.
        return MathUtil.inputModulus(angle, 0.0, 360.0);//Wrap angle between 0 and 360
    }
    
    //The relative encoders lose their values upon robot shutdown. 
    //We create a method to reset the encoders to correct values upon startup.
    public void resetEncoders(){
        driveEncoder.setPosition(0);
        turningEncoder.setPosition(getAbsoluteEncoderDegrees());
    }

    //Get the current state of the module.
    public SwerveModuleState getState() {
        return new SwerveModuleState(getDriveVelocity(), Rotation2d.fromDegrees(getTurningPosition()));
    }
    
    //Method used to drive(!!) the module
    public void setDesiredState(SwerveModuleState state) {
        if(Math.abs(state.speedMetersPerSecond) <0.001){ 
            stop(); //If the desired velocity (from the controller input) is less than x, stop the motors (so they don't reset to 0 degrees, which is quite annoying when driving)
            return; // Exit the method immediately, or else the stop() will be overridden by the following lines
        }
        state.optimize(getState().angle); //This makes it so the wheels never have to turn more than 90 degrees to get to a setpoint
        driveMotor.set(state.speedMetersPerSecond / DriveConstants.kPhysicalMaxSpeedMetersPerSecond); //Set the desired speed and divide it by the max speed to get a value between 0 and 1 to input to the motor
        turningMotor.set(turningPIDController.calculate(getTurningPosition(), state.angle.getDegrees())); //Compares the wheel's current angle to the target angle, calculates a motor output with the PIDcontroller, sets it to the turning motor
    }
    
    //Stop the motors
    public void stop(){
        driveMotor.set(0);
        turningMotor.set(0);
    }

    //Get the current rotation of the module (using encoders)
    public Rotation2d getTurningRotation() {
        return Rotation2d.fromDegrees(getTurningPosition());
    }

    //Get the current position of the module (using encoders)
    public SwerveModulePosition getPosition() {
        return new SwerveModulePosition(getDrivePosition(), getTurningRotation());
    }
    
}
