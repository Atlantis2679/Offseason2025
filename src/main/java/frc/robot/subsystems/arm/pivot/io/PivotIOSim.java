package frc.robot.subsystems.arm.pivot.io;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.wpilibj.simulation.SingleJointedArmSim;
import frc.robot.subsystems.arm.pivot.PivotConstants;
import team2679.atlantiskit.logfields.LogFieldsTable;

public class PivotIOSim extends PivotIO {
    private final SingleJointedArmSim pivotMotor;

    public PivotIOSim(LogFieldsTable fieldsTable, PivotConstants constants) {
        super(fieldsTable);
        pivotMotor = new SingleJointedArmSim(
            DCMotor.getNEO(1),
            constants.jointGearRatio,
            constants.jkgMetersSquared,
            constants.armLengthMeters,
            Math.toRadians(constants.lowerBound),
            Math.toRadians(constants.upperBound),
            true,
            constants.angleOffset);
    }

    @Override
    protected void periodicBeforeFields() {
        pivotMotor.update(0.02);
    }

    // Inputs:
    @Override
    protected double getMotorCurrent() {
        return pivotMotor.getCurrentDrawAmps();
    }

    @Override
    protected double getPivotAngleDegrees() {
        return Math.toDegrees(pivotMotor.getAngleRads());
    }

    // Outputs:
    @Override
    public void setVoltage(double voltage) {
        pivotMotor.setInputVoltage(-voltage);
    }

    @Override
    protected boolean getIsEncoderConnected() {
        return false;
    }
}