package org.firstinspires.ftc.teamcode.Test.dtf_base_libraries.Behaviors;

import org.firstinspires.ftc.robotcore.external.matrices.VectorF;
import org.firstinspires.ftc.teamcode.Test.dtf_base_libraries.HardwareControllers.DualWheelLauncher;
import org.firstinspires.ftc.teamcode.Test.dtf_base_libraries.Segments.Line;
import org.firstinspires.ftc.teamcode.Test.dtf_base_libraries.HardwareControllers.MecanumRobotController;
import org.firstinspires.ftc.teamcode.Test.dtf_base_libraries.HardwareControllers.RobotController;
import org.firstinspires.ftc.teamcode.Test.dtf_base_libraries.SegmentedPath;
import org.firstinspires.ftc.teamcode.Test.dtf_base_libraries.HardwareControllers.Transfer;


public class Launch extends Behavior {


    private final double totalTime;
    private final DualWheelLauncher launcher;
    private SegmentedPath holdPath;

    private double startTime;
    private double elapsedTime;
    Transfer transfer;

    public Launch(double totalTime, DualWheelLauncher launcher, Transfer transfer, double rpm) {
        this.totalTime = totalTime;
        this.launcher = launcher;
        this.transfer = transfer;
        launcher.setLauncherRPM(rpm);
    }

    @Override
    void onStart(RobotController robot, double currentTime) {
        startTime = currentTime;
        elapsedTime = 0;
        holdPath = new SegmentedPath();
        VectorF pos = ((MecanumRobotController) robot).localizer.getPose();
        holdPath.add(new Line(pos, pos, Math.max(totalTime, 0.1)));
        launcher.launch();
        transfer.turnOn();
    }

    @Override
    void onUpdate(RobotController robot, double currentTime) {
        elapsedTime = currentTime - startTime;
        ((MecanumRobotController) robot).followPath(holdPath, Math.min(elapsedTime, totalTime));
        launcher.update();


    }

    @Override
    protected void onFinish(RobotController rc, double currentTime) {

        ((MecanumRobotController) rc).setTargetVelocity(new VectorF(0, 0, 0));
        launcher.stopLaunching();
        launcher.update();
        transfer.turnOff();
    }

    @Override
    public boolean isFinished() {
        return elapsedTime >= totalTime;
    }
}
