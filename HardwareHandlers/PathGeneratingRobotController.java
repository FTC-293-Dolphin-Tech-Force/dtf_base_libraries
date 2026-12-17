package org.firstinspires.ftc.teamcode.Test.dtf_base_libraries.HardwareControllers;

import android.util.Pair;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.matrices.VectorF;
import org.firstinspires.ftc.teamcode.Test.AStar.EightDirectionalFieldMap;
import org.firstinspires.ftc.teamcode.Test.AStar.Node;
import org.firstinspires.ftc.teamcode.Test.LimeLightPositioning.RobotCollisionDetection;
import org.firstinspires.ftc.teamcode.Test.NerualElements.NetworkParts.Network;
import org.firstinspires.ftc.teamcode.Test.NerualElements.Storage.NeuralNetworkStorageBucket;
import org.firstinspires.ftc.teamcode.Test.Training.StepCorners;
import org.firstinspires.ftc.teamcode.Test.dtf_base_libraries.Behaviors.BasicBehavior;
import org.firstinspires.ftc.teamcode.Test.dtf_base_libraries.Behaviors.MoveAndIntake;
import org.firstinspires.ftc.teamcode.Test.dtf_base_libraries.RobotState;
import org.firstinspires.ftc.teamcode.Test.dtf_base_libraries.SegmentedPath;
import org.firstinspires.ftc.teamcode.Test.dtf_base_libraries.Segments.Line;
import org.firstinspires.ftc.teamcode.Test.dtf_base_libraries.Segments.Segment;

import java.io.File;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.stream.DoubleStream;

public class PathGeneratingRobotController extends MecanumRobotController {

    public Transfer t;
    RobotState currentState;

    Network network;
    public EightDirectionalFieldMap map;

    VectorF[] launchingPos = {
            new VectorF(1.3f, 0.3f, (float)Math.PI),
            new VectorF(1.3f, -0.3f, (float)Math.PI),
            new VectorF(-1.3f, -0.3f, (float)Math.PI),
            new VectorF(-1.3f, -0.3f, (float)Math.PI)
    };

    double rpm = 4309;

    public DcMotor intake;
    public DualWheelLauncher launcher;

    public PathGeneratingRobotController(HardwareMap hardwareMap, ElapsedTime _runtime, String[] motorNames, boolean[] _reversedList, PIDFCoefficients[] _PIDList, double _dt, double[] _dimensionsLWR, Localizer _localizer, String filename){
        super(hardwareMap, _runtime, motorNames, _reversedList, _PIDList, _dt, _dimensionsLWR, _localizer);
        try {
            network = NeuralNetworkStorageBucket.constructNeuralNetworkFromFile(new File(filename));
            currentState = RobotState.READY;
        } catch (Exception e) {}
    }

    public PathGeneratingRobotController(HardwareMap hardwareMap, ElapsedTime _runtime, String[] motorNames, boolean[] _reversedList, PIDFCoefficients[] _PIDList, double _dt, double[] _dimensionsLWR, Localizer _localizer, EightDirectionalFieldMap map){
        super(hardwareMap, _runtime, motorNames, _reversedList, _PIDList, _dt, _dimensionsLWR, _localizer);
        this.map = map;
    }

    public PathGeneratingRobotController(HardwareMap hardwareMap, ElapsedTime _runtime, String[] motorNames, boolean[] _reversedList, PIDFCoefficients[] _PIDList, double _dt, double[] _dimensionsLWR, Localizer _localizer, DualWheelLauncher launcher, DcMotor intake, Transfer t, EightDirectionalFieldMap map){
        super(hardwareMap, _runtime, motorNames, _reversedList, _PIDList, _dt, _dimensionsLWR, _localizer);
        this.map = map;
        this.intake = intake;
        this.launcher = launcher;
        this.t = t;
    }

    public PathGeneratingRobotController(HardwareMap hardwareMap, ElapsedTime _runtime, String[] motorNames, boolean[] _reversedList, PIDFCoefficients[] _PIDList, double _dt, double[] _dimensionsLWR, Localizer _localizer, Network _network){
        super(hardwareMap, _runtime, motorNames, _reversedList, _PIDList, _dt, _dimensionsLWR, _localizer);
        network = _network;
        currentState = RobotState.READY;
    }

    public BasicBehavior generatePathWithNetwork(VectorF currentPos, VectorF desiredPos, Telemetry telemetry){
        double totalTime = 0;

        ArrayList<Segment> paths = new ArrayList<>();

        double[] currentP = {currentPos.get(0), currentPos.get(1), currentPos.get(2)};
        double[] desiredP = {desiredPos.get(0), desiredPos.get(1), desiredPos.get(2)};
        telemetry.addData("Loop", "Not Started, about to begin");
        telemetry.update();
        boolean finished = false;
        while(!finished){
            double[] inputs = DoubleStream.concat(Arrays.stream(currentP), Arrays.stream(desiredP))
                    .toArray();
            telemetry.addData("Predict", "begin "+paths.size());
            telemetry.update();
            List<Double> outputs = network.predict(inputs);
            telemetry.addData("Predict", "finished "+paths.size());
            telemetry.update();
            int choice = StepCorners.bestUsefulChoice(outputs, currentPos, desiredPos);
            telemetry.addData("Corner", "Created");
            Line line = StepCorners.lineFor(choice, currentPos, desiredPos);
            telemetry.addData("choice", choice);

            if(RobotCollisionDetection.collides(line)){
                telemetry.addData("Collides", "True");
                continue;
            }
            totalTime += line.getDuration();
            paths.add(line);
            currentP = new double[]{line.getEndPose().get(0), line.getEndPose().get(1), line.getEndPose().get(2)};
            if(choice == 0){
                telemetry.addData("Loop", "Finished");
                finished = true;
            }
        }

        SegmentedPath path = new SegmentedPath(paths);
        BasicBehavior behavior = new BasicBehavior(path, totalTime);
        return behavior;
    }



    public RobotState getState(){
        return currentState;
    }

    public void setState(RobotState state){
        currentState = state;
    }


    public static double SPEED = 0.4;
    public static double TURN_SPEED = 1.5;
    public static double SETTLE_TIME = 1.0;


    public BasicBehavior generatePathWithAStar(VectorF currentPos, VectorF desiredPos, Telemetry telemetry, boolean allowWallContact){
        VectorF cP = metersToInches(currentPos);
        VectorF dP = metersToInches(desiredPos);
        ArrayList<Node> path = map.eightDirectionalAStar(Math.round(cP.get(0)), Math.round(cP.get(1)),
                Math.round(dP.get(0)), Math.round(dP.get(1)), allowWallContact);

        if (path == null || path.size() < 2) {
            if (telemetry != null) telemetry.addLine("A*: no path");
            return null;
        }

        float startH = currentPos.get(2);
        float endH = (float) (startH + wrap(desiredPos.get(2) - startH));

        ArrayList<Segment> segments = new ArrayList<>();
        double total = 0;
        VectorF from = currentPos;

        for (int i = 1; i < path.size(); i++) {
            boolean last = (i == path.size() - 1);
            Node n = path.get(i);
            VectorF to = last
                    ? new VectorF(desiredPos.get(0), desiredPos.get(1), startH)
                    : new VectorF(n.x / 39.37008f, n.y / 39.37008f, startH);
            double length = Math.hypot(to.get(0) - from.get(0), to.get(1) - from.get(1));
            double duration = Math.max(0.5, length / SPEED);
            segments.add(new Line(from, to, duration));
            total += duration;
            from = to;
        }

        double turn = Math.abs(endH - startH);
        if (turn > 0.01) {
            double turnTime = Math.max(1.0, turn / TURN_SPEED);
            segments.add(new Line(from, new VectorF(desiredPos.get(0), desiredPos.get(1), endH), turnTime));
            total += turnTime;
        }

        if (telemetry != null) telemetry.addData("A*", "%d Lines, %.1f s", segments.size(), total);
        return new BasicBehavior(new SegmentedPath(segments), total + SETTLE_TIME);
    }

    static double wrap(double a) {
        while (a > Math.PI) a -= 2 * Math.PI;
        while (a < -Math.PI) a += 2 * Math.PI;
        return a;
    }

    public VectorF metersToInches(VectorF input){
        return new VectorF(input.get(0) * 39.37008f, input.get(1) * 39.37008f, input.get(2));
    }

    public VectorF inchesToMeters(VectorF input){
        return new VectorF(input.get(0) / 39.37008f, input.get(1) / 39.37008f, input.get(2));
    }

    public BasicBehavior generatePathWithAStarWithoutSmooth(VectorF currentPos, VectorF desiredPos, Telemetry telemetry, boolean allowWallContact){
        VectorF cP = metersToInches(currentPos);
        VectorF dP = metersToInches(desiredPos);

        int x = Math.round(cP.get(0));
        int y = Math.round(cP.get(1));
        int x2 = Math.round(dP.get(0));
        int y2 = Math.round(dP.get(1));
        ArrayList<Node> path = map.eightDirectionalAStarWithoutSmooth(x, y, x2, y2, allowWallContact);

        if(path == null || path.size() < 2){
            return null;
        }

        ArrayList<Segment> segments = new ArrayList<>();
        int totalD = 0;
        for(int i = 0; i < path.size()-1; i++){
            Node n1 = path.get(i);
            Node n2 = path.get(i+1);
            VectorF start = new VectorF(n1.x, n1.y, 0);
            VectorF end = new VectorF(n2.x, n2.y, 0);
            segments.add(new Line(inchesToMeters(start), inchesToMeters(end), .05));
            totalD += 5;
        }
        return new BasicBehavior(new SegmentedPath(segments), totalD);
    }



    public Pair<MoveAndIntake, Double> lineUpForShotWhileIntaking(VectorF currentPose,Telemetry telemetry) {
        BasicBehavior behavior = generatePathWithAStar(currentPose, launchingPos[0], telemetry, false);
        if (behavior == null) behavior = generatePathWithAStar(currentPose, launchingPos[0], telemetry, true);
        if (behavior == null) return null;
        MoveAndIntake move = new MoveAndIntake(launchingPos[0], intake, telemetry);
        return new Pair<>(move, rpm);
    }

    public Pair<BasicBehavior, Double> lineUpForShot(VectorF currentPose, Telemetry telemetry) {
        BasicBehavior behavior = generatePathWithAStar(currentPose, launchingPos[1], telemetry, false);
        if (behavior == null) behavior = generatePathWithAStar(currentPose, launchingPos[1], telemetry, true);
        if (behavior == null) return null;
        return new Pair<>(behavior, rpm);
    }



}
