package org.firstinspires.ftc.teamcode.Test.dtf_base_libraries.Behaviors;

import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.matrices.VectorF;
import org.firstinspires.ftc.teamcode.Test.dtf_base_libraries.HardwareControllers.MecanumRobotController;
import org.firstinspires.ftc.teamcode.Test.dtf_base_libraries.HardwareControllers.PathGeneratingRobotController;
import org.firstinspires.ftc.teamcode.Test.dtf_base_libraries.HardwareControllers.RobotController;
import org.firstinspires.ftc.teamcode.Test.dtf_base_libraries.SegmentedPath;

import java.util.Vector;

public class MoveAndIntake extends Behavior {

    protected double totalTime;

    protected SegmentedPath path;

    protected VectorF pos;

    protected double startTime;
    protected boolean isFinished;

    protected double elapsedTime;

    protected Telemetry t;

    private DcMotor intake;
    public MoveAndIntake(VectorF pos, DcMotor intake, Telemetry t, double time) {
        this.intake = intake;
        this.pos = pos;
        this.t = t;
        this.totalTime = time;
    }

    public MoveAndIntake(VectorF pos, DcMotor intake, Telemetry t) {
        this.intake = intake;
        this.pos = pos;
        this.t = t;
        this.totalTime = -1000;
    }


    @Override
    void onStart(RobotController robot, double currentTime) {
        startTime = currentTime;
        elapsedTime = 0;
        VectorF pos = robot.localizer.getPose();
        VectorF currentPos = new VectorF(pos.get(0), pos.get(1), pos.get(2));
        BasicBehavior behavior = ((PathGeneratingRobotController) robot).generatePathWithAStar(currentPos, pos, t, false);
        path = behavior.path;
        if(totalTime == -1000){
         totalTime = behavior.totalTime;
        }
    }

    @Override
    public void onUpdate(RobotController robot, double currentTime) {
        elapsedTime = currentTime - startTime;
        ((MecanumRobotController) robot).followPath(path, elapsedTime);
        intake.setPower(-1);
    }

    @Override
    protected void onFinish(RobotController robot, double currentTime) {
        ((MecanumRobotController)robot).setTargetVelocity(new VectorF(0,0,0));
        intake.setPower(0);

    }

    @Override
    public boolean isFinished() {
        return elapsedTime >= totalTime;
    }


}
