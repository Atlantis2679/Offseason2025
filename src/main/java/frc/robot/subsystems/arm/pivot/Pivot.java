package frc.robot.subsystems.arm.pivot;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.wpilibj.util.Color;
import edu.wpi.first.wpilibj.util.Color8Bit;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import team2679.atlantiskit.logfields.LogFieldsTable;
import team2679.atlantiskit.periodicalerts.PeriodicAlertsGroup;
import team2679.atlantiskit.tunables.Tunable;
import team2679.atlantiskit.tunables.TunableBuilder;
import team2679.atlantiskit.tunables.TunablesManager;
import team2679.atlantiskit.tunables.extensions.TunableArmFeedforward;
import team2679.atlantiskit.tunables.extensions.TunableTrapezoidProfile;
import team2679.atlantiskit.helpers.RotationalSensorHelper;
import frc.robot.Robot;
import frc.robot.subsystems.arm.pivot.io.PivotIO;
import frc.robot.subsystems.arm.pivot.io.PivotIOSim;
import frc.robot.subsystems.arm.pivot.io.PivotIOSparkMax;

public class Pivot extends SubsystemBase implements Tunable {
    private final LogFieldsTable fieldsTable;

    private final PivotIO io;

    private final PivotVisualizer realVisualizer;
    private final PivotVisualizer desiredPivotVisualizer;

    private final RotationalSensorHelper pivotRotationalHelper;

    private final TunableTrapezoidProfile pivotTrapezoid;

    private PIDController pivotPidController;

    private TunableArmFeedforward pivotFeedforward;

    public final PivotConstants constants;
    
    private final Debouncer encoderConnectedDebouncer;

    public Pivot(LogFieldsTable fieldsTable, PivotConstants constants) {
        this.constants = constants;
        this.fieldsTable = fieldsTable;
        io = Robot.isSimulation() ? new PivotIOSim(fieldsTable, constants) : new PivotIOSparkMax(fieldsTable, constants);
        fieldsTable.update();

        pivotFeedforward = new TunableArmFeedforward(constants.kS, constants.kG, constants.kV, constants.kA);
        pivotTrapezoid = new TunableTrapezoidProfile(
            new TrapezoidProfile.Constraints(constants.maxVelocityDegPerSecond, constants.maxAccelerationDegPerSecSquared));
        pivotPidController = new PIDController(constants.kP, constants.kI, constants.kD);
        encoderConnectedDebouncer = new Debouncer(constants.debouncerSeconds);

        realVisualizer = new PivotVisualizer(fieldsTable, "Real Visualizer", new Color8Bit(Color.kPurple));
        desiredPivotVisualizer = new PivotVisualizer(fieldsTable, "Desired Visualizer", new Color8Bit(Color.kYellow));

        pivotRotationalHelper = new RotationalSensorHelper(io.angle.getAsDouble(), constants.angleOffset);

        TunablesManager.add("Pivot", (Tunable) this);

        PeriodicAlertsGroup.defaultInstance.addErrorAlert(() -> "Pivot: Encoder Disconnected!", () -> !getEncoderConnectedDebouncer());
    }

    @Override
    public void periodic() {
        pivotRotationalHelper.update(io.angle.getAsDouble());
        realVisualizer.update(getAngleDegrees());

        fieldsTable.recordOutput("current command", getCurrentCommand() != null ? getCurrentCommand().getName() : "None");
    
        fieldsTable.recordOutput("defualt command", getDefaultCommand() != null ? getDefaultCommand().getName() : "None");

        fieldsTable.recordOutput("angle", getAngleDegrees());
        fieldsTable.recordOutput("velocity", pivotRotationalHelper.getVelocity());
        fieldsTable.recordOutput("is encoder connected", getEncoderConnectedDebouncer());
    }

    public void setPivotVoltage(double voltage) {
        if((getAngleDegrees() > constants.lowerBound && voltage > 0)
            || (getAngleDegrees() < constants.upperBound && voltage < 0)) {
            voltage = 0.0;
        }
        voltage = MathUtil.clamp(voltage, -constants.maxVoltage, constants.maxVoltage);
        fieldsTable.recordOutput("voltage", voltage);
        io.setVoltage(voltage);
    }

    public void stop() {
        fieldsTable.recordOutput("voltage", 0.0);
        io.setVoltage(0);
    }

    public double getAngleDegrees() {
        return pivotRotationalHelper.getAngle();
    }

    public double getVelocity() {
        return pivotRotationalHelper.getVelocity();
    }

    public boolean getEncoderConnectedDebouncer() {
        return encoderConnectedDebouncer.calculate(io.isEncoderConnected.getAsBoolean());
    }

    public double calculateFeedForward(double desiredAngleDegrees, double desiredSpeed, boolean usePID) {
        fieldsTable.recordOutput("desired angle", desiredAngleDegrees);
        fieldsTable.recordOutput("desired speed", desiredSpeed);
        desiredPivotVisualizer.update(desiredAngleDegrees);
        double speed = pivotFeedforward.calculate(Math.toRadians(desiredAngleDegrees), desiredSpeed);
        if (usePID && !isAtAngle(desiredAngleDegrees)) {
            speed += pivotPidController.calculate(getAngleDegrees(), desiredAngleDegrees);
        }
        return speed;
    }

    public TrapezoidProfile.State calculateTrapezoidProfile(double time, TrapezoidProfile.State initialState,
            TrapezoidProfile.State goalState) {
        return pivotTrapezoid.calculate(time, initialState, goalState);
    }

    public boolean isAtAngle(double desiredAngleDegrees) {
        return Math.abs(desiredAngleDegrees - getAngleDegrees()) < constants.angleTolerenceDegrees;
    }

    public void resetPID() {
        pivotPidController.reset();
    }

    public void initTunable(TunableBuilder builder) {
        builder.addChild("Pivot PID", pivotPidController);
        builder.addChild("Pivot feedforward", pivotFeedforward);
        builder.addChild("Pivot Trapezoid profile", pivotTrapezoid);
        builder.addChild("Pivot rotational helper", pivotRotationalHelper);
        builder.addDoubleProperty("Pivot lower bound angle", () -> constants.lowerBound, (angle) -> constants.lowerBound = angle);
        builder.addDoubleProperty("Pivot upper bound angle", () -> constants.upperBound, (angle) -> constants.upperBound = angle);
        builder.addDoubleProperty("Pivot upper bound", () -> constants.upperBound,
            (newUpperBound) -> {
                constants.upperBound = newUpperBound;
                pivotRotationalHelper.enableContinuousWrap(constants.lowerBound, newUpperBound);
            });
        builder.addDoubleProperty("Pivot lower bound", () -> constants.lowerBound,
            (newLowerBound) -> {
                constants.lowerBound = newLowerBound;
                pivotRotationalHelper.enableContinuousWrap(newLowerBound, constants.upperBound);
            });
    }
}