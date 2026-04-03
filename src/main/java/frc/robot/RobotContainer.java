// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import frc.robot.commands.AutoAdjusterCommand;
import frc.robot.commands.DefaultDriveCommand;
import frc.robot.subsystems.drive.SwerveDrive;
import frc.robot.util.PigeonWrapper;
import frc.robot.util.controllers.ThrustmasterJoystick;

public class RobotContainer {

	private final ThrustmasterJoystick driverLeft = new ThrustmasterJoystick(0);
	private final ThrustmasterJoystick driverRight = new ThrustmasterJoystick(1);
	
	private final PigeonWrapper kPigeon = new PigeonWrapper(0);
	private final SwerveDrive kSwerveDrive = new SwerveDrive(kPigeon);

	private SendableChooser<Command> autoChooser = new SendableChooser<Command>();


  	public RobotContainer() {
    	configureBindings();
		addAutonomousRoutines();
  	}

  	private void configureBindings() {

		Commands.runOnce(() -> new AutoAdjusterCommand(kSwerveDrive), kSwerveDrive);
		
		kSwerveDrive.setDefaultCommand(new DefaultDriveCommand(
				kSwerveDrive,
				() -> nonInvSquare(-driverLeft.getY()),
				() -> nonInvSquare(-driverLeft.getX()),
				() -> nonInvSquare(-driverRight.getX()),
				() -> driverLeft.getTrigger(),
				() -> driverRight.getTrigger(),
				() -> true));
	}

	private static double nonInvSquare(double axis) {
		double deadbanded = MathUtil.applyDeadband(axis, Constants.Operator.kStickDeadband);
		double squared = Math.abs(deadbanded) * deadbanded;
		return squared;
	}

	private void addAutonomousRoutines() {
		autoChooser.addOption("\"Go AFK\" (Null)", new InstantCommand());
		SmartDashboard.putData("Auto Mode", autoChooser);
	}

	public Command getAutonomousCommand() {
		return autoChooser.getSelected();
	}

	public void onRobotEnable() {
		kPigeon.onEnable();
	}
}
