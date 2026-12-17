package org.firstinspires.ftc.teamcode.Test.dtf_base_libraries;

import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.matrices.VectorF;
import org.firstinspires.ftc.teamcode.Test.AStar.EightDirectionalFieldMap;
import org.firstinspires.ftc.teamcode.Test.LimeLightPositioning.Positioner;
import org.firstinspires.ftc.teamcode.Test.dtf_base_libraries.Behaviors.BasicBehavior;
import org.firstinspires.ftc.teamcode.Test.dtf_base_libraries.Behaviors.Behavior;
import org.firstinspires.ftc.teamcode.Test.dtf_base_libraries.Behaviors.Launch;
import org.firstinspires.ftc.teamcode.Test.dtf_base_libraries.Behaviors.LineUpShot;
import org.firstinspires.ftc.teamcode.Test.dtf_base_libraries.Behaviors.Localize;
import org.firstinspires.ftc.teamcode.Test.dtf_base_libraries.Behaviors.Move;
import org.firstinspires.ftc.teamcode.Test.dtf_base_libraries.Behaviors.MoveAndIntake;
import org.firstinspires.ftc.teamcode.Test.dtf_base_libraries.Behaviors.MoveToPoint;
import org.firstinspires.ftc.teamcode.Test.dtf_base_libraries.Behaviors.Turn;
import org.firstinspires.ftc.teamcode.Test.dtf_base_libraries.HardwareControllers.DualWheelLauncher;
import org.firstinspires.ftc.teamcode.Test.dtf_base_libraries.HardwareControllers.PathGeneratingRobotController;
import org.firstinspires.ftc.teamcode.Test.dtf_base_libraries.HardwareControllers.PinpointLocalizer;
import org.firstinspires.ftc.teamcode.Test.dtf_base_libraries.HardwareControllers.Transfer;
import org.firstinspires.ftc.teamcode.Test.dtf_base_libraries.Segments.Line;
import org.firstinspires.ftc.teamcode.Test.dtf_base_libraries.Segments.Stop;

import java.util.Vector;

public class RobotPlanner {

    PinpointLocalizer localizer;
    PathGeneratingRobotController rc;
    Positioner positioner;
    EightDirectionalFieldMap map;
    BehaviorManager behaviors;
    DualWheelLauncher launcher;

    Telemetry telemetry;

    Transfer transfer;


    public RobotPlanner(
            PinpointLocalizer localizer,
            PathGeneratingRobotController rc,
            Positioner positioner,
            ElapsedTime timer,
            Telemetry telemetry){

        this.localizer = localizer;
        this.rc = rc;
        this.positioner = positioner;
        this.map = rc.map;
        this.behaviors = new BehaviorManager(rc,timer);
        this.launcher = rc.launcher;
        this.telemetry = telemetry;
        this.transfer = rc.t;

    }

    public void addPlan(Plan plan, double time, VectorF... inputs){

        if(plan == Plan.MOVE){

            behaviors.add(addMove(inputs));

        }else if(plan == Plan.INTAKE){
            behaviors.add(addIntake(inputs, time));

        }else if(plan == Plan.TURN){
            behaviors.add(addTurn(inputs[0].get(0), time));

        }else if(plan == Plan.SHOOT){
            behaviors.add(addShoot(time, inputs));

        }else if(plan == Plan.LINE_UP_FOR_SHOT){
            behaviors.add(addLineUpShot(inputs));

        }else if(plan == Plan.LOCALIZE){

            behaviors.add(new Localize(positioner, localizer, time, inputs[0].get(0)>0));

        }else if(plan == Plan.MAPPLESS_MOVE) {
            SegmentedPath trajectory = new SegmentedPath();
            trajectory.add(new Line(inputs[0], inputs[1], time));
            behaviors.add(new BasicBehavior(trajectory, time*1.5));

        }else if(plan == Plan.MOVE_TO_POINT){

            behaviors.add(addMoveToPoint(inputs[0], telemetry));

        }else{
            throw new IllegalArgumentException("Invalid plan");
        }


    }

    public void addPlan(Plan plan, VectorF... inputs){

        if(plan == Plan.MAPPLESS_MOVE || plan == Plan.TURN || plan == Plan.SHOOT || plan == Plan.LOCALIZE){
            throw new IllegalArgumentException("Invalid plan, Needs a Time");
        }

        if(plan == Plan.MOVE){

            behaviors.add(addMove(inputs));

        }else if(plan == Plan.INTAKE) {
            behaviors.add(addIntake(inputs));
        }
        else if(plan == Plan.LINE_UP_FOR_SHOT){
            behaviors.add(addLineUpShot(inputs));

        }else if(plan == Plan.MOVE_TO_POINT){

            behaviors.add(addMoveToPoint(inputs[0], telemetry));

        }else{
            throw new IllegalArgumentException("Invalid plan");
        }

    }

    public Behavior addMove(VectorF[] inputs){

            if(inputs.length <2){
                return new Move(inputs[0], telemetry);
            }

            return rc.generatePathWithAStar(inputs[0], inputs[1], telemetry,false);
    }

    public MoveAndIntake addIntake(VectorF[] inputs, double time){

            return new MoveAndIntake(inputs[0],rc.intake, telemetry, time);

    }

    public MoveAndIntake addIntake(VectorF[] inputs){
        return new MoveAndIntake(inputs[0], rc.intake, telemetry);

    }

    public MoveToPoint addMoveToPoint(VectorF pos, Telemetry t){
        return new MoveToPoint(pos, t);
    }

    public Turn addTurn(double rad, double time){

        return new Turn(rad, time);
    }

    public Launch addShoot(double time, VectorF[] inputs){
        double rpm = inputs[0].get(0);
        return new Launch(time, launcher, transfer,rpm);
    }

    public LineUpShot addLineUpShot(VectorF[] inputs){
        return new LineUpShot(telemetry, inputs[0].get(0)>0);
    }

    public void add(Behavior b){
        behaviors.add(b);
    }

    public void update(){
        localizer.updatePose();
        behaviors.update();
    }


    public boolean isBusy(){
        return behaviors.isBusy();
    }




}
