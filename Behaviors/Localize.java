package org.firstinspires.ftc.teamcode.Test.dtf_base_libraries.Behaviors;

import org.firstinspires.ftc.robotcore.external.matrices.VectorF;
import org.firstinspires.ftc.teamcode.Test.LimeLightPositioning.Positioner;
import org.firstinspires.ftc.teamcode.Test.dtf_base_libraries.HardwareControllers.MecanumRobotController;
import org.firstinspires.ftc.teamcode.Test.dtf_base_libraries.HardwareControllers.PinpointLocalizer;
import org.firstinspires.ftc.teamcode.Test.dtf_base_libraries.HardwareControllers.RobotController;
import org.firstinspires.ftc.teamcode.Test.dtf_base_libraries.SegmentedPath;
import org.firstinspires.ftc.teamcode.Test.dtf_base_libraries.Segments.Segment;
import org.firstinspires.ftc.teamcode.Test.dtf_base_libraries.Segments.Stop;

import java.util.ArrayList;
import java.util.List;

/**
 * Holds the robot still and fixes the Pinpoint from the HIVE AprilTags.
 *
 * useTagHeading = true  -> heading from the tags (use at the start of the match)
 * useTagHeading = false -> heading from the Pinpoint (use for re-fixes during the match; more accurate)
 */
public class Localize extends Behavior {

    public static int READINGS = 10;            // frames in a row that must agree (steadyXYH uses 10)
    public static double AGREE_M = 0.05;        // each within 5 cm of the average
    public static double AGREE_DEG = 5;         // and within 5 deg (only checked with tag heading)
    public static double SETTLE_S = 0.25;       // let the robot stop shaking before reading
    public static double MAX_JUMP_M = 0.5;      // mid-run: a fix this far from the Pinpoint is treated as bad
    public static long MAP_TIMEOUT_MS = 1000;   // most time spent picking the map
    public static boolean LOAD_MAP = true;

    private final Positioner positioner;
    private final PinpointLocalizer localizer;
    private final double timeout;
    private final boolean useTagHeading;

    private SegmentedPath hold;
    private double startTime, elapsedTime;
    private final List<double[]> got = new ArrayList<>();   // {dx, dy, dh} = tags minus Pinpoint
    private boolean fixed = false, done = false;
    private int rejected = 0;
    private String result = "not run";

    public Localize(Positioner positioner, PinpointLocalizer localizer, double timeout, boolean useTagHeading) {
        this.positioner = positioner;
        this.localizer = localizer;
        this.timeout = timeout;
        this.useTagHeading = useTagHeading;
    }

    @Override
    void onStart(RobotController robot, double currentTime) {
        got.clear();
        fixed = false;
        done = false;
        rejected = 0;
        result = "looking for tags";

        ArrayList<Segment> s = new ArrayList<>();
        s.add(new Stop(localizer.getPose(), Math.max(timeout, 0.1)));   // Stop copies the numbers
        hold = new SegmentedPath(s);
        ((MecanumRobotController) robot).followPath(hold, 0);

        if (LOAD_MAP) {
            final long end = System.currentTimeMillis() + MAP_TIMEOUT_MS;
            positioner.loadMap();
        }

        startTime = currentTime;   // the map check doesn't use up the timeout
        elapsedTime = 0;
    }

    @Override
    void onUpdate(RobotController robot, double currentTime) {
        if (done) return;

        elapsedTime = currentTime - startTime;
        ((MecanumRobotController) robot).followPath(hold, Math.min(elapsedTime, timeout));
        if (elapsedTime < SETTLE_S) return;

        VectorF q = localizer.getPose();
        double qx = q.get(0), qy = q.get(1), qh = q.get(2);

        double[] r = positioner.readOnce(useTagHeading ? Double.NaN : qh);   // never waits; null if no new frame
        if (r == null) return;

        double dx = r[0] - qx, dy = r[1] - qy;
        double dh = useTagHeading ? wrap(r[2] - qh) : 0;

        if (!useTagHeading && Math.hypot(dx, dy) > MAX_JUMP_M) {   // way off from where we know we are: bad frame
            rejected++;
            return;
        }

        got.add(new double[]{dx, dy, dh});
        if (got.size() > READINGS) got.remove(0);
        if (got.size() < READINGS) return;

        double mx = 0, my = 0, sin = 0, cos = 0;
        for (double[] g : got) { mx += g[0]; my += g[1]; sin += Math.sin(g[2]); cos += Math.cos(g[2]); }
        mx /= got.size();
        my /= got.size();
        double mh = Math.atan2(sin, cos);

        for (double[] g : got) {
            if (Math.hypot(g[0] - mx, g[1] - my) > AGREE_M) return;
            if (Math.abs(Math.toDegrees(wrap(g[2] - mh))) > AGREE_DEG) return;
        }

        double x = qx + mx, y = qy + my, h = wrap(qh + mh);
        localizer.setFieldPose(x, y, h);
        fixed = true;
        done = true;
        result = String.format("fixed x %.2f, y %.2f, h %.0f deg (moved %.1f cm, %.0f deg)%s",
                x, y, Math.toDegrees(h), 100 * Math.hypot(mx, my), Math.toDegrees(mh),
                rejected > 0 ? ", " + rejected + " bad frames ignored" : "");
    }

    @Override
    protected void onFinish(RobotController rc, double currentTime) {
        ((MecanumRobotController) rc).setTargetVelocity(new VectorF(0, 0, 0));
        if (!fixed) result = "NO FIX (timed out, kept Pinpoint)" + (rejected > 0 ? ", " + rejected + " bad frames" : "");
        done = true;
    }

    @Override
    public boolean isFinished() {
        return done || elapsedTime >= timeout;
    }

    /** True if the tags fixed the position. */
    public boolean fixed() { return fixed; }

    /** For telemetry. */
    public String result() { return result; }

    private static double wrap(double a) {
        while (a > Math.PI) a -= 2 * Math.PI;
        while (a < -Math.PI) a += 2 * Math.PI;
        return a;
    }
}
