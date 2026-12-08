
package frc.robot.subsystems;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.math.MathUtil;
import java.util.function.Supplier;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.RelativeEncoder;
import edu.wpi.first.wpilibj.drive.DifferentialDrive;
import com.revrobotics.ResetMode;
import com.revrobotics.PersistMode;

public class tankDrive extends SubsystemBase {
    SparkMax leftMotorCeleb;
    SparkMax rightMotorCeleb;
    SparkMax leftMotorFan;
    SparkMax rightMotorFan;
    //Nice analogy! Actually shorter than whatever I used - Jason 
        
    double leftMotorSpeed; 
    double rightMotorSpeed; 
    // I don't understand :( which one do u need help with, I'm going over the code. so far so good
    // cause it can and it will-Sanjay 
    // Everything....?? Uhm.... sure?
    // what is happening
    // Jarvis, code this for us please
    //Jarvis is not gonna help you now - Jason
    final RelativeEncoder leftEncoder;
    final RelativeEncoder rightEncoder;
    
    private final DifferentialDrive curving;
    private final double maxSpeed = 0.9; // 1 M/s 
    final double wheelDiameter = 0.1524;
    final double gearRatio = 8.45;
    public tankDrive() {
     
        leftMotorCeleb = new SparkMax(6, MotorType.kBrushless);
        rightMotorCeleb = new SparkMax(3, MotorType.kBrushless);
        leftMotorFan = new SparkMax(4, MotorType.kBrushless);
        rightMotorFan = new SparkMax(5, MotorType.kBrushless);

        SparkMaxConfig leftFollowerConfig = new SparkMaxConfig();
        leftFollowerConfig.follow(leftMotorCeleb);

        leftMotorFan.configure(leftFollowerConfig,ResetMode.kResetSafeParameters,PersistMode.kPersistParameters);

        SparkMaxConfig rightFollowerConfig = new SparkMaxConfig();
        rightFollowerConfig.follow(rightMotorCeleb);

        rightMotorFan.configure(rightFollowerConfig,ResetMode.kResetSafeParameters,PersistMode.kPersistParameters);
        
        SparkMaxConfig rightInvertConfig = new SparkMaxConfig();
        rightInvertConfig.inverted(true);

        rightMotorCeleb.configure(rightInvertConfig,ResetMode.kResetSafeParameters,PersistMode.kPersistParameters);

        leftEncoder = leftMotorCeleb.getEncoder();
        rightEncoder = rightMotorCeleb.getEncoder();

        curving = new DifferentialDrive(leftMotorCeleb, rightMotorCeleb);
    }
      public void drive(double xSpeed, double zRotation, boolean allowTurnInPlace) {
        curving.curvatureDrive(xSpeed, zRotation, true);
    }
    // deadband for robot- prevents stick drift
 public void moveRobot(Supplier<Double> x, Supplier<Double> y){
  double myX = x.get();
  double myY = y.get();
  
  if (Math.abs(x.get())> 0.1 || Math.abs(y.get())>0.1){
  rightMotorSpeed = (myX - myY)* maxSpeed / 2;
  leftMotorSpeed = -(myX + myY)* maxSpeed / 2;
  rightMotorCeleb.set(rightMotorSpeed);
  leftMotorCeleb.set(leftMotorSpeed);
  }
  else{
    rightMotorCeleb.set(0);

    leftMotorCeleb.set(0);}
  }

//gets the distance traveled by the left and right wheels in meters, as well as the average distance and heading in degrees
public double getLeftDistanceMeters(){
  return (-(leftEncoder.getPosition()/gearRatio)*Math.PI*wheelDiameter);
}
public double getRightDistanceMeters(){
  return(rightEncoder.getPosition()/gearRatio)*Math.PI*wheelDiameter;
}
public double getAverageDistanceMeters(){
  return(((getLeftDistanceMeters())+getRightDistanceMeters())/2);
}
public double getHeadDegrees(){
  double radians  = (getRightDistanceMeters()-getLeftDistanceMeters())/ 0.572;
  return MathUtil.inputModulus(Math.toDegrees(radians), -180, 180);
}

public void resetEncoder(){
  leftEncoder.setPosition(0);
  rightEncoder.setPosition(0);
  
}

public void stopMotor(){
  rightMotorCeleb.set(0);
  rightMotorFan.set(0);
  leftMotorCeleb.set(0);
  leftMotorFan.set(0);

}

@Override
  public void periodic() {
     curving.feed();
  } 
}


  

