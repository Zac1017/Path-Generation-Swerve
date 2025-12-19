package frc.robot.commands;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.math.trajectory.TrapezoidProfile.Constraints;
import edu.wpi.first.math.trajectory.TrapezoidProfile.State;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants;
import frc.robot.subsystems.drive.SwerveDrive;

// command to test method of rotating with motion profile
public class RotateTo extends Command {
    
    private SwerveDrive swerve;
    private double targetHeading;
    private TrapezoidProfile thetaMotionProfile;
    private Timer elapsedTimer;

    public RotateTo(double targetHeading, SwerveDrive swerve) {
        this.targetHeading = targetHeading;
        this.swerve = swerve;
        this.thetaMotionProfile = new TrapezoidProfile(new Constraints(Constants.Chassis.kMaxAngularVelocity, 1.0)); // find this
        this.elapsedTimer = new Timer();
        addRequirements(swerve);
    }

    @Override
    public void initialize() {
        elapsedTimer.start();
    }

    @Override
    public void execute() {
        swerve.drive(
            new Translation2d(0, 0),
            thetaMotionProfile.calculate(
                elapsedTimer.get(),
                new State(swerve.getYaw().getRadians(),0), 
                new State(targetHeading,0)
            ).velocity,
            true, 
            false);
    }

    @Override
    public boolean isFinished() {
        return MathUtil.isNear(targetHeading, swerve.getYaw().getRadians(), 0.05);
    }
}
