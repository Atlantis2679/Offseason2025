package frc.robot.subsystems.arm;

import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.arm.Arm.TargetAngles;
import frc.robot.subsystems.arm.ArmConstants.Commands;

public class ArmCommands {
    private Arm arm;

    public ArmCommands(Arm arm) {
        this.arm = arm;
    }

    public Command moveToPosition(DoubleSupplier x, DoubleSupplier y) {
        return moveToAngle(() -> arm.calculateAnglesFromPose(x.getAsDouble(), y.getAsDouble()));
    }

    public Command moveToAngle(Supplier<TargetAngles> angles) {
        return arm.firstPivotCmd.moveToAngle(() -> angles.get().firstAngle())
            .alongWith(arm.secondPivotCmd.moveToAngle(() -> angles.get().secondAngle()))
            .withName("Arm move to angle");
    }

    public Command moveToAngle(TargetAngles angles) {
        return moveToAngle(() -> angles);
    }

    public Command moveToL2() {
        return moveToPosition(() -> Commands.l2X, () -> Commands.l2Y);
    }

    public Command moveToL3() {
        return moveToPosition(() -> Commands.l3X, () -> Commands.l3Y);
    }

    public Command manualController(DoubleSupplier firstPivotSpeed, DoubleSupplier secondPivotSpeed) {
        return arm.firstPivotCmd.manualController(firstPivotSpeed)
            .alongWith(arm.secondPivotCmd.manualController(secondPivotSpeed))
            .withName("Arm manual controller");
    }
}
