package frc.robot.subsystems.arm;

import frc.robot.RobotMap.CANBUS;
import frc.robot.subsystems.arm.pivot.PivotConstants;

public class ArmConstants {
    public static final double DISTANCE_TOLERANCE_METERS = 0.3;

    public static final PivotConstants FIRST_PIVOT_CONSTANTS = new PivotConstants() {{
        this.name = "";
        this.motorId = CANBUS.FIRST_PIVOT_MOTOR_ID;
        this.encoderId = CANBUS.SECOND_PIVOT_MOTOR_ID;
    
        this.maxVoltage = 12;
        this.currentLimit = 30;
    
        this.armLengthMeters = 0;
    
        this.kP = 0;
        this.kI = 0;
        this.kD = 0;
    
        this.kS = 0;
        this.kG = 0;
        this.kV = 0;
        this.kA = 0;
    
        this.lowerBound = 0;
        this.upperBound = 0;
    
        this.maxVelocityDegPerSecond = 0;
        this.maxAccelerationDegPerSecSquared = 0;
    
        this.angleOffset = 0;
    
        this.debouncerSeconds = 0.1;
    
        this.angleTolerenceDegrees = 4;
    
        this.jointGearRatio = 300;
        this.jkgMetersSquared = 0;
    }};

    public static class Commands {
        public static final double l2X = 0;
        public static final double l2Y = 0;
        public static final double l3X = 0;
        public static final double l3Y = 0;
    }
}
