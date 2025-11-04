package frc.robot.subsystems.arm.pivot.io;

import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;

import edu.wpi.first.wpilibj.DutyCycleEncoder;
import frc.robot.subsystems.arm.pivot.PivotConstants;
import team2679.atlantiskit.logfields.LogFieldsTable;

public class PivotIOSparkMax extends PivotIO {
    private final SparkMax pivotMotor;
    private final DutyCycleEncoder encoder;
    private final SparkMaxConfig config = new SparkMaxConfig();

    public PivotIOSparkMax(LogFieldsTable fieldsTable, PivotConstants constants) {
        super(fieldsTable);
        encoder = new DutyCycleEncoder(constants.encoderId);
        pivotMotor = new SparkMax(constants.motorId, MotorType.kBrushless);
        config.smartCurrentLimit(constants.currentLimit);
        config.idleMode(IdleMode.kBrake);
        pivotMotor.configure(config, ResetMode.kResetSafeParameters, PersistMode.kNoPersistParameters);
        encoder.setDutyCycleRange(0, 1);
    }

    // Inputs:
    @Override
    protected double getMotorCurrent() {
        return pivotMotor.getOutputCurrent();
    }

    @Override
    protected double getPivotAngleDegrees() {
        return encoder.get() * 360;
    }

    // Outputs:
    @Override
    public void setVoltage(double voltage) {
        pivotMotor.setVoltage(voltage);
    }

    @Override
    protected boolean getIsEncoderConnected() {
        return encoder.isConnected();
    }
}