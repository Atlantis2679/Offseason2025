package frc.robot;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.subsystems.arm.Arm;
import frc.robot.subsystems.arm.ArmCommands;
import frc.robot.utils.NaturalXboxController;

public class RobotContainer {
    public RobotContainer() {
        configureBindings();
    }

    private void configureBindings() {
        ArmCommands armCommands = new ArmCommands(new Arm());
        NaturalXboxController xboxController = new NaturalXboxController(0);
        xboxController.a().whileTrue(armCommands.moveToL2());
        xboxController.b().whileTrue(armCommands.moveToL3());
        xboxController.y().whileTrue(armCommands.manualController(xboxController::getLeftY, xboxController::getRightY));
    }

    public Command getAutonomousCommand() {
        return Commands.print("No autonomous command configured");
    }
}
