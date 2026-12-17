package org.firstinspires.ftc.teamcode.Test.dtf_base_libraries.Behaviors;


import org.firstinspires.ftc.robotcore.external.matrices.VectorF;
import org.firstinspires.ftc.teamcode.Test.dtf_base_libraries.HardwareControllers.MecanumRobotController;
import org.firstinspires.ftc.teamcode.Test.dtf_base_libraries.HardwareControllers.RobotController;
import org.firstinspires.ftc.teamcode.Test.dtf_base_libraries.SegmentedPath;

public class BasicBehavior extends Behavior {

    public SegmentedPath path;
    public double totalTime;

    public double startTime;
    public boolean isFinished;

    public double elapsedTime;

    public BasicBehavior(SegmentedPath path, double totalTime) {
        this.path = path;
        this.totalTime = totalTime;

    }

    public SegmentedPath getPath(){
        return path;
    }

    @Override
    public void onStart(RobotController robot, double currentTime) {
        startTime = currentTime;
        elapsedTime = 0;
    }

    @Override
    protected void onFinish(RobotController robot, double currentTime) {
        ((MecanumRobotController)robot).setTargetVelocity(new VectorF(0,0,0));

    }

    @Override
    protected void onUpdate(RobotController robot, double currentTime) {
        elapsedTime = currentTime - startTime;
        ((MecanumRobotController) robot).followPath(path, elapsedTime);
    }



    @Override
    public boolean isFinished() {
        return elapsedTime >= totalTime;
    }

    public void increaseTime(double timeIncrease){
        totalTime+=timeIncrease;
    }

    public void endBehavior(){
        elapsedTime = totalTime;

    }

}
