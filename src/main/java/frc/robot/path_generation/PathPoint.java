package frc.robot.path_generation;

public class PathPoint extends PVector {
    public double height;
    
    public PathPoint(double x, double y, double height) {
        super(x, y);
        this.height = height;
    }

    public PathPoint(PVector pVector) {
        super(pVector.x, pVector.y);
        this.height = 0;
    }

}
