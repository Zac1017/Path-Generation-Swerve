package frc.robot.path_generation;

import java.util.ArrayList;

import edu.wpi.first.math.Pair;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants;
import frc.robot.subsystems.drive.SwerveDrive;

public class PathTo extends Command {

    public static enum PathingProfile {

        SHORT_ADJUSTMENT(0,0,0),
        LONG_RANGE(0,0,0);

        double kP;
        double kI;
        double kD;

        PathingProfile(double kP, double kI, double kD) {
            this.kP = kP;
            this.kI = kI;
            this.kD = kD;
        }
    }
    
    private SwerveDrive swerveDrive;
    private Pair<ArrayList<PathPoint>,Boolean> path;

    private boolean pathIsValid;
    private boolean forceValid;
    private boolean isFinished;
    private boolean finishOnceDone;

    private Timer elapsedTimer;
    private double lastRetryTimestamp;
    private double Latency;

    private double pathProgress;
    private boolean followPath;
    
    private double targetVelocity;
    private PVector targetPosition;
    private PVector initialPosition;

    private PIDController xVelController;
    private PIDController yVelController;
    private PIDController thetaController;

    // TODO: Implement collision detection in execute with acceleration from gyro

    public PathTo(PVector targetPosition, SwerveDrive swerve) {
        this(PVector.poseToPVector(swerve.getEstimatedPose()), targetPosition, false, false, PathingProfile.LONG_RANGE, swerve);
    }

    public PathTo(PVector targetPosition, PathingProfile profile, SwerveDrive swerve) {
        this(PVector.poseToPVector(swerve.getEstimatedPose()), targetPosition, false, false, PathingProfile.LONG_RANGE, swerve);
    }

    public PathTo(PVector initialPosition, PVector targetPosition, boolean forceValid, boolean finishOnceDone, PathingProfile pathingProfile, SwerveDrive swerve) {
        this.initialPosition = initialPosition;
        this.targetPosition = targetPosition;
        this.pathIsValid = false;
        this.forceValid = forceValid;
        this.followPath = true;
        this.finishOnceDone = finishOnceDone;
        this.isFinished = false;
        this.elapsedTimer = new Timer();

        xVelController = new PIDController(pathingProfile.kP, pathingProfile.kI, pathingProfile.kD);
        yVelController = new PIDController(pathingProfile.kP, pathingProfile.kI, pathingProfile.kD);
        thetaController = new PIDController(Constants.Pathing.RotationConstants.kP, Constants.Pathing.RotationConstants.kI, Constants.Pathing.RotationConstants.kD);
    }

    @Override
    public void initialize() {
        this.path = PathGeneration.generatePath(null, null, swerveDrive);
        pathIsValid = this.path.getSecond().booleanValue() || forceValid;
        if (!pathIsValid) {
            elapsedTimer.restart();
            followPath = false;
        }
    }

    @Override
    public void execute() {
        if (!pathIsValid && elapsedTimer.get() > Constants.PathGeneration.kRetryPathingDelay) {
            this.path = PathGeneration.generatePath(null, null, swerveDrive);
            pathIsValid = this.path.getSecond().booleanValue() || forceValid;
            return;
        }

        if (pathProgress >= 1.0) {
            followPath = false;
            swerveDrive.setChassisSpeeds(new ChassisSpeeds(0,0,0));
            if (finishOnceDone) isFinished = true;
            return;
        }

        double dt = findStepForLength(pathProgress, Constants.Chassis.kMaxSpeed * 0.02, 0,1);
        PVector currentPosition = catmullRomSpline(pathProgress);
        PVector targetPos = catmullRomSpline(pathProgress + dt);
        
        PVector deltaMove = targetPos.minus(currentPosition);
        PVector deltaV = deltaMove.norm().scalar(Constants.Chassis.kMaxSpeed);
        
        swerveDrive.drive(
            new Translation2d(deltaV.x, deltaV.y),
            0.0, // TODO: change to rotation controller
            true, 
            true);
        
        Latency = elapsedTimer.get();
    }

    private PVector catmullRomPoint(double t, PVector p0, PVector p1, PVector p2, PVector p3) {
        double t2 = t*t;
        double t3 = t2*t;

        double b0 = 0.5 * (-t3 + 2.0*t2 - t);
        double b1 = 0.5 * (3.0*t3 - 5.0*t2 + 2.0);
        double b2 = 0.5 * (-3.0*t3 + 4.0*t2 + t);
        double b3 = 0.5 * (t3 - t2);
        
        return new PVector(
            b0 * p0.x + b1 * p1.x + b2 * p2.x + b3 * p3.x,
            b0 * p0.y + b1 * p1.y + b2 * p2.y + b3 * p3.y
        );
    }

    // returns the x and y coordinates for a point on a catmull rom spline at progress t 0-1
    public PVector catmullRomSpline(double t) {
        if (path.getFirst().size() < 4) {
            if (path.getFirst().isEmpty()) return PVector.kOrigin;
            else return path.getFirst().get(0);
        }

        int numSegments = path.getFirst().size() - 3;
        double tSegment = t*((double)numSegments);
        int idxSegment = ((int)tSegment);
        double tLocal = tSegment - idxSegment;

        idxSegment = Math.min(idxSegment, numSegments-1);

        PVector p0 = path.getFirst().get(idxSegment);
        PVector p1 = path.getFirst().get(idxSegment+1);
        PVector p2 = path.getFirst().get(idxSegment+2);
        PVector p3 = path.getFirst().get(idxSegment+3);

        return catmullRomPoint(tLocal, p0, p1, p2, p3);
    }

    
    private double findStepForLength(double t, double targetLength, double minStep, double maxStep) {

        double GOLDEN_RATIO_COMP = 0.38196601125;

        double currentStep = minStep + GOLDEN_RATIO_COMP * (maxStep - minStep);
        double previousBestStep = currentStep;
        double secondPreviousBestStep = currentStep;

        double currentError = Math.abs(catmullRomSpline(t + currentStep).minus(catmullRomSpline(t)).distanceTo(new PVector(0, 0)) - targetLength);
        double previousError = currentError;
        double secondPreviousError = currentError;

        double proposedStepChange = 0;
        double lastStepChange = 0;

        for (int iteration = 0; iteration < 30; iteration++) {
            double intervalMidpoint = 0.5 * (minStep + maxStep);

            double parabolaNumerator =
                (currentStep - previousBestStep) * (currentError - secondPreviousError)
                - (currentStep - secondPreviousBestStep) * (currentError - previousError);

            double parabolaDenominator =
                2 * ((currentStep - previousBestStep) * (currentError - secondPreviousError)
                - (currentStep - secondPreviousBestStep) * (currentError - previousError));

            if (parabolaDenominator != 0 && Math.abs(parabolaNumerator) < Math.abs(0.5 * parabolaDenominator * lastStepChange)) {
                proposedStepChange = parabolaNumerator / parabolaDenominator;
            } else {
                lastStepChange = (currentStep < intervalMidpoint)
                    ? maxStep - currentStep
                    : minStep - currentStep;
                proposedStepChange = GOLDEN_RATIO_COMP * lastStepChange;
            }

            double candidateStep = currentStep + proposedStepChange;
            double candidateError = Math.abs(catmullRomSpline(t + candidateStep).minus(catmullRomSpline(t)).distanceTo(new PVector(0, 0)) - targetLength);

            if (candidateError < currentError) {
                if (candidateStep < currentStep) maxStep = currentStep;
                else minStep = currentStep;

                secondPreviousBestStep = previousBestStep;
                secondPreviousError = previousError;
                previousBestStep = currentStep;
                previousError = currentError;
                currentStep = candidateStep;
                currentError = candidateError;
            } else {
                if (candidateStep < currentStep) minStep = candidateStep;
                else maxStep = candidateStep;

                if (candidateError < previousError) {
                    secondPreviousBestStep = previousBestStep;
                    secondPreviousError = previousError;
                    previousBestStep = candidateStep;
                    previousError = candidateError;
                }
            }
        }   
        return currentStep;
    }
    
    @Override
    public void end(boolean interrupted) {
        swerveDrive.setChassisSpeeds(new ChassisSpeeds());
    }

    @Override
    public boolean isFinished() {
        return isFinished;
    }
}
