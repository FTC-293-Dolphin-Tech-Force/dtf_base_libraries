package org.firstinspires.ftc.teamcode.Test.dtf_base_libraries.Behaviors;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.matrices.VectorF;
import org.firstinspires.ftc.teamcode.Test.dtf_base_libraries.HardwareControllers.MecanumRobotController;
import org.firstinspires.ftc.teamcode.Test.dtf_base_libraries.HardwareControllers.PathGeneratingRobotController;
import org.firstinspires.ftc.teamcode.Test.dtf_base_libraries.HardwareControllers.RobotController;

public class MoveToPoint extends Move{


    public MoveToPoint(VectorF pos, Telemetry telemetry) {
        super(pos, telemetry);
    }

    @Override
    public void onStart(RobotController robot, double currentTime) {
        VectorF p = ((MecanumRobotController) robot).localizer.getPose();
        VectorF startPos = new VectorF(p.get(0), p.get(1), p.get(2));
        PathGeneratingRobotController rc = (PathGeneratingRobotController) robot;
        BasicBehavior behavior = rc.generatePathWithAStar(startPos, incrementedPos, t, false);
        if (behavior == null) behavior = rc.generatePathWithAStar(startPos, incrementedPos, t, true);

        startTime = currentTime;
        elapsedTime = 0;
        if (behavior == null) { totalTime = 0; return; }

        totalTime = behavior.totalTime;
        path = behavior.getPath();
    }
}
