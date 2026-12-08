package Subsystems;

import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkAbsoluteEncoder;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkFlexConfig;
import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.REVLibError;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Arm extends SubsystemBase{

    public static SparkFlexConfig DefaultConfig = new SparkFlexConfig();

    public static final double PICKUP_POSITION = 0.528;
    public static final double CARRY_POSITION = 0.313;

    private SparkFlex arm;
    private SparkAbsoluteEncoder absoluteEncoder;

    public static final int kmotorCanID5 = 5;

    public double speedlimit = 0.2;
    private static final double kfineScale = 0.5;



    static {
        DefaultConfig.smartCurrentLimit(50);
        DefaultConfig.idleMode(IdleMode.kCoast);
        DefaultConfig.openLoopRampRate(1.0);
        DefaultConfig.inverted(true);
        DefaultConfig.signals.absoluteEncoderPositionAlwaysOn(true);
    }


    public void init(){
        arm = new SparkFlex(kmotorCanID5, MotorType.kBrushless);
        arm.configure(DefaultConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
        absoluteEncoder = arm.getAbsoluteEncoder();
        // Measured values in the same units as the original encoder display.
        SmartDashboard.putNumber("Arm/Presets/Pickup", PICKUP_POSITION);
        SmartDashboard.putNumber("Arm/Presets/Start Driving", 0.500);
        SmartDashboard.putNumber("Arm/Presets/Carry", CARRY_POSITION);
        SmartDashboard.putNumber("Arm/Presets/Drop", 0.520);
    }

    @Override
    public void periodic() {
        double position = getAbsolutePosition();
        boolean valid = Double.isFinite(position);
        SmartDashboard.putBoolean("Arm/Absolute Encoder Read OK", valid);
        SmartDashboard.putNumber("Arm/Absolute Encoder Position", valid ? position : Double.NaN);
    }

    public double getAbsolutePosition() {
        double position = absoluteEncoder.getPosition();
        return arm.getLastError() == REVLibError.kOk ? position : Double.NaN;
    }

    public void raise(double speed){
        raise(speed, false);
    }

    public void raise(double speed, boolean fine){
        speed = MathUtil.applyDeadband(speed, 0.05);

        if (speed != 0.0) {
            double limit = fine ? speedlimit*kfineScale : speedlimit;
            arm.set(speed*limit);
        }
        else {
            arm.stopMotor();
        }
    }
}
