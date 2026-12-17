package org.firstinspires.ftc.teamcode.Test.dtf_base_libraries.Behaviors;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.matrices.VectorF;
import org.firstinspires.ftc.teamcode.Test.dtf_base_libraries.HardwareControllers.MecanumRobotController;
import org.firstinspires.ftc.teamcode.Test.dtf_base_libraries.HardwareControllers.PathGeneratingRobotController;
import org.firstinspires.ftc.teamcode.Test.dtf_base_libraries.HardwareControllers.RobotController;
import org.firstinspires.ftc.teamcode.Test.dtf_base_libraries.SegmentedPath;

public class Move extends Behavior {

    protected VectorF incrementedPos;
    protected double totalTime;

    protected SegmentedPath path;

    protected double startTime;
    protected boolean isFinished;

    protected double elapsedTime;

    protected Telemetry t;

    public Move(VectorF pos, Telemetry telemetry) {
        this.incrementedPos = pos;
        this.t = telemetry;
    }


    @Override
    public void onStart(RobotController robot, double currentTime) {
        VectorF p = ((MecanumRobotController) robot).localizer.getPose();
        VectorF startPos = new VectorF(p.get(0), p.get(1), p.get(2));
        VectorF endPos = new VectorF(
                p.get(0)+incrementedPos.get(0),
                p.get(1)+incrementedPos.get(1),
                p.get(2)+incrementedPos.get(2)
        );
        PathGeneratingRobotController rc = (PathGeneratingRobotController) robot;
        BasicBehavior behavior = rc.generatePathWithAStar(startPos, endPos, t, false);
        if (behavior == null) behavior = rc.generatePathWithAStar(startPos, endPos, t, true);   // retry like LaunchAuto

        startTime = currentTime;
        elapsedTime = 0;
        if (behavior == null) { totalTime = 0; return; }

        totalTime = behavior.totalTime;
        path = behavior.getPath();
    }

    @Override
    protected void onFinish(RobotController robot, double currentTime) {
        ((MecanumRobotController)robot).setTargetVelocity(new VectorF(0,0,0));

    }

    @Override
    public boolean isFinished() {
        return elapsedTime >= totalTime;
    }

    @Override
    protected void onUpdate(RobotController robot, double currentTime) {
        elapsedTime = currentTime - startTime;
        ((MecanumRobotController) robot).followPath(path, elapsedTime);
    }


}
