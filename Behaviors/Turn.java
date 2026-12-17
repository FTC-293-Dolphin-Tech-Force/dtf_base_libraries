package org.firstinspires.ftc.teamcode.Test.dtf_base_libraries.Behaviors;

import org.firstinspires.ftc.robotcore.external.matrices.VectorF;
import org.firstinspires.ftc.teamcode.Test.dtf_base_libraries.Segments.Line;
import org.firstinspires.ftc.teamcode.Test.dtf_base_libraries.HardwareControllers.MecanumRobotController;
import org.firstinspires.ftc.teamcode.Test.dtf_base_libraries.HardwareControllers.RobotController;
import org.firstinspires.ftc.teamcode.Test.dtf_base_libraries.SegmentedPath;

public class Turn extends Behavior {

    double startTime;
    double elapsedTime;
    double rad;
    double totalTime;
    SegmentedPath path;

    public Turn(double rad, double time){
        totalTime = time;
        this.rad = rad;
    }

    @Override
    void onStart(RobotController robot, double currentTime) {
        VectorF pos = ((MecanumRobotController) robot).localizer.getPose();
        path = new SegmentedPath();
        path.add(new Line(pos,  new VectorF(pos.get(0),pos.get(1), (float)rad), totalTime));
        startTime = currentTime;
        elapsedTime = 0;
    }

    @Override
    void onUpdate(RobotController robot, double currentTime) {
        elapsedTime = currentTime - startTime;
        ((MecanumRobotController) robot).followPath(path, elapsedTime);
    }

    @Override
    protected void onFinish(RobotController robot, double currentTime) {
        ((MecanumRobotController)robot).setTargetVelocity(new VectorF(0,0,0));

    }

    @Override
    public boolean isFinished() {
        return elapsedTime >= totalTime;
    }


}
