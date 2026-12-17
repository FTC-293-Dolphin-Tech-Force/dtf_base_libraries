package org.firstinspires.ftc.teamcode.Test.dtf_base_libraries.Behaviors;

import android.util.Pair;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.matrices.VectorF;
import org.firstinspires.ftc.teamcode.Test.dtf_base_libraries.HardwareControllers.MecanumRobotController;
import org.firstinspires.ftc.teamcode.Test.dtf_base_libraries.HardwareControllers.PathGeneratingRobotController;
import org.firstinspires.ftc.teamcode.Test.dtf_base_libraries.HardwareControllers.RobotController;
import org.firstinspires.ftc.teamcode.Test.dtf_base_libraries.SegmentedPath;

public class LineUpShot extends Behavior {


    protected SegmentedPath path;
    protected double totalTime;

    protected double startTime;
    protected boolean isFinished;


    protected double elapsedTime;
    Telemetry t;
    boolean withIntake;

    public LineUpShot(Telemetry t, boolean withIntake){

        this.t = t;
        this.withIntake = withIntake;
    }




    @Override
    public void onStart(RobotController robot, double currentTime) {


            Pair<BasicBehavior, Double > move = ((PathGeneratingRobotController) robot).lineUpForShot(robot.localizer.getPose(),t);
            path = move.first.getPath();
            ((PathGeneratingRobotController) robot).launcher.setLauncherRPM(move.second);
            totalTime = move.first.totalTime;


        startTime = currentTime;
        elapsedTime = 0;
    }

    @Override
    protected void onFinish(RobotController robot, double currentTime) {
        ((MecanumRobotController)robot).setTargetVelocity(new VectorF(0,0,0));
        if(withIntake){
            ((PathGeneratingRobotController)robot).intake.setPower(0);
        }
    }

    @Override
    protected void onUpdate(RobotController robot, double currentTime) {
        elapsedTime = currentTime - startTime;
        ((MecanumRobotController) robot).followPath(path, elapsedTime);
        if(withIntake){
            ((PathGeneratingRobotController)robot).intake.setPower(-1);
        }
    }



    @Override
    public boolean isFinished() {
        return elapsedTime >= totalTime;
    }


    public void endBehavior(){
        elapsedTime = totalTime;

    }

}
