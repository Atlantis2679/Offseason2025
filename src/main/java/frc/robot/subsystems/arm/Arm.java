package frc.robot.subsystems.arm;

import frc.robot.subsystems.arm.pivot.Pivot;
import frc.robot.subsystems.arm.pivot.PivotCommands;
import team2679.atlantiskit.logfields.LogFieldsTable;
import team2679.atlantiskit.tunables.Tunable;
import team2679.atlantiskit.tunables.TunableBuilder;

import static frc.robot.subsystems.arm.ArmConstants.*;

public class Arm implements Tunable {
    private final LogFieldsTable fieldsTable = new LogFieldsTable("Arm");

    private final Pivot firstPivot = new Pivot(fieldsTable.getSubTable(FIRST_PIVOT_CONSTANTS.name), FIRST_PIVOT_CONSTANTS);
    private final Pivot secondPivot = new Pivot(fieldsTable.getSubTable(FIRST_PIVOT_CONSTANTS.name), FIRST_PIVOT_CONSTANTS);

    public final PivotCommands firstPivotCmd = new PivotCommands(firstPivot);
    public final PivotCommands secondPivotCmd = new PivotCommands(secondPivot);    
    
    public Arm() { }

    public record TargetAngles(double firstAngle, double secondAngle) {};

    public TargetAngles calculateAnglesFromPose(double x, double y) {
        double distaceFromZero = Math.sqrt(Math.pow(x, 2) + Math.pow(y, 2));
        double firstArmLength = firstPivot.constants.armLengthMeters;
        double secondArmLength = secondPivot.constants.armLengthMeters;
        if (distaceFromZero > firstArmLength + secondArmLength) {
            return null;
        }
        if (distaceFromZero < Math.abs(firstArmLength = secondArmLength)) {
            return null;
        }
        double alpha = Math.acos(
            Math.pow(distaceFromZero, 2) + Math.pow(firstArmLength, 2) - Math.pow(secondArmLength, 2) /
            2 * firstArmLength * distaceFromZero);
        double beta = Math.acos(
            Math.pow(firstArmLength, 2) + Math.pow(secondArmLength, 2) - Math.pow(distaceFromZero, 2) /
            2 * firstArmLength * secondArmLength);
        double firstAngle;
        double secondAngle;
        double firstDistance = Math.sqrt(Math.pow(Math.atan2(y, x) - alpha, 2) + Math.pow(Math.PI - beta, 2));
        double secondDistance = Math.sqrt(Math.pow(Math.atan2(y, x) + alpha, 2) + Math.pow(beta - Math.PI, 2));
        if (firstDistance < secondDistance) {
            firstAngle = Math.atan2(y, x) - alpha;
            secondAngle = Math.PI - beta;
        } else {
            firstAngle = Math.atan2(y, x) + alpha;
            secondAngle = beta - Math.PI;
        }
        return new TargetAngles(firstAngle, secondAngle);
    }

    public double getX() {
        return Math.cos(firstPivot.getAngleDegrees()) * firstPivot.constants.armLengthMeters + 
            Math.cos(firstPivot.getAngleDegrees() + secondPivot.getAngleDegrees()) * secondPivot.constants.armLengthMeters;
    }

    public double getY() {
        return Math.sin(firstPivot.getAngleDegrees()) * firstPivot.constants.armLengthMeters + 
            Math.sin(firstPivot.getAngleDegrees() + secondPivot.getAngleDegrees()) * secondPivot.constants.armLengthMeters;
    }

    public boolean isAtPosition(double x, double y) {
        return Math.sqrt(Math.pow(2, x - getX()) + Math.pow(2, y - getY())) < DISTANCE_TOLERANCE_METERS;
    }

    public void stop() {
        firstPivot.stop();
        secondPivot.stop();
    }

    @Override
    public void initTunable(TunableBuilder builder) {
        builder.addChild(firstPivot.constants.name, (Tunable) firstPivot);
        builder.addChild(secondPivot.constants.name, (Tunable) secondPivot);
    }
}
