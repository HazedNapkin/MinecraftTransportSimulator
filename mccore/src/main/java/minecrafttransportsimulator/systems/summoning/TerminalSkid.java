package minecrafttransportsimulator.systems.summoning;

import java.util.Arrays;

import minecrafttransportsimulator.baseclasses.Point3D;
import minecrafttransportsimulator.baseclasses.RotationMatrix;
import minecrafttransportsimulator.systems.navigation.PoseChecker;
import minecrafttransportsimulator.systems.navigation.Route;
import minecrafttransportsimulator.systems.navigation.RouteGoal;
import minecrafttransportsimulator.systems.navigation.SpeedProfile;
import minecrafttransportsimulator.systems.navigation.TerrainMap;
import minecrafttransportsimulator.systems.navigation.VehicleShape;

/**
 * What a ground vehicle's skid to a stop beside the caller may do, for the skid and scripted arrival modes
 * ({@link ArrivalMode}): which way its tail may swing out, how far that swings it to the side, and how far out the
 * skid starts.  Kept apart from the job so tests and the scorecard decide the same way it does.
 * <p>
 * The ground autopilot skids the vehicle in a straight line from where it starts skidding to the goal, turning evenly
 * to the goal's heading, not along the route.  So a skid only starts where the vehicle fits all along that line, kept
 * clear of the caller: further back, where the route curves, the line would cut the corner, through whatever the
 * route went round, or through the caller.
 *
 * @author HazedNapkin
 */
final class TerminalSkid {
    /**The fewest blocks out a skid starts, so it's still a skid, and the most, so it starts where the caller can see it.**/
    static final double MIN_TRIGGER_DISTANCE = 6;
    static final double MAX_TRIGGER_DISTANCE = 18;
    /**The least braking the trigger distance is worked out for, in m/s per second, so a soft skid still starts near enough.**/
    private static final double MIN_TRIGGER_BRAKING = 4;
    /**How much further out than it needs to stop the skid starts, as a multiple, so it doesn't stop short.**/
    private static final double TRIGGER_MARGIN = 1.15;
    /**Most degrees of tail-out checked at once as it sweeps round at the goal.  15 keeps a car's corner within a block of where it was checked.**/
    private static final double SWEEP_STEP = 15;
    /**A tail-out of this many degrees or less is no skid, so it stays straight.**/
    private static final double MIN_ANGLE = 5;
    /**How far apart a skid's line is checked, in blocks: a quarter of a block, as a car's corner moves little more than that between checks.**/
    private static final double LINE_STEP = 0.25;

    private TerminalSkid() {
    }

    /**
     * Which way the tail swings out at the goal: +1 left, -1 right, or 0 to stay straight if it can't swing either way
     * without hitting something or coming near the caller where they stand.  Away from the caller first, so the side
     * facing them comes round towards them.
     */
    static double chooseDirection(PoseChecker checker, RouteGoal goal, Point3D caller, double peakAngle) {
        if (peakAngle <= MIN_ANGLE || goal == null) {
            return 0;
        }
        double toCallerYaw = VehicleSummonJob.yawTowards(goal.getGround(), caller);
        double callerSide = RotationMatrix.clampAngle(toCallerYaw - goal.yaw);
        double preferred = callerSide >= 0 ? -1 : 1;
        checker.keepClear(caller, VehicleSummonJob.PLAYER_RADIUS);
        if (canSweep(checker, goal, preferred, peakAngle)) {
            return preferred;
        }
        if (canSweep(checker, goal, -preferred, peakAngle)) {
            return -preferred;
        }
        return 0;
    }

    /**True if the vehicle fits at the goal at every yaw its tail swings through, swinging the way given.**/
    static boolean canSweep(PoseChecker checker, RouteGoal goal, double dir, double peakAngle) {
        int steps = Math.max(3, (int) Math.ceil(peakAngle / SWEEP_STEP));
        for (int i = 1; i <= steps; ++i) {
            double yaw = RotationMatrix.clampAngle(goal.yaw + dir * peakAngle * i / steps);
            if (!checker.canDrive(goal.x, goal.y, goal.z, yaw)) {
                return false;
            }
        }
        return true;
    }

    /**
     * How far to the side of where it would be driving straight the vehicle's furthest end swings in a skid with the
     * tail out by up to the angle, in degrees, in blocks: what has to be kept clear beside the route while it skids.
     */
    static double getTailSwing(VehicleShape shape, double peakAngle) {
        return Math.max(shape.front, shape.back) * Math.sin(Math.toRadians(Math.min(90, Math.max(0, peakAngle))));
    }

    /**
     * How far from the end of the route, in blocks and no further than maxDistance, a skid may start: the furthest
     * back pose, looking back from the end with nothing between, from which the vehicle fits all along the straight
     * line to the end, as the autopilot skids it, at the heading it would have there.  The checker keeps clear of
     * whatever it's been told to, like the caller.  The distances are how far along the route each pose is, as
     * {@link SpeedProfile#distances}.  At most a few dozen lines are checked, once a route.
     */
    static double getSkidReach(PoseChecker checker, Route route, double[] distances, double maxDistance) {
        int last = route.poses.size() - 1;
        Route.Pose end = route.poses.get(last);
        double reach = 0;
        for (int i = last - 1; i >= 0 && distances[last] - distances[i] <= maxDistance; --i) {
            Route.Pose from = route.poses.get(i);
            if (from.reverse || from.pivot || !fitsAlongLine(checker, from, end)) {
                break;
            }
            reach = distances[last] - distances[i];
        }
        return reach;
    }

    /**True if the vehicle fits all along the straight line from the pose to the end, turning evenly to the end's heading.**/
    private static boolean fitsAlongLine(PoseChecker checker, Route.Pose from, Route.Pose end) {
        int steps = Math.max(1, (int) Math.ceil(Math.hypot(end.x - from.x, end.z - from.z) / LINE_STEP));
        double turn = RotationMatrix.clampAngle(end.yaw - from.yaw);
        int y = from.y;
        double headroom = checker.shape.top - checker.shape.bottom;
        for (int step = 1; step <= steps; ++step) {
            double t = (double) step / steps;
            double x = from.x + (end.x - from.x) * t;
            double z = from.z + (end.z - from.z) * t;
            y = checker.terrain.findSurface((int) Math.floor(x), (int) Math.floor(z), y, 1, 2, headroom);
            if (y == TerrainMap.NO_SURFACE || !checker.canDrive(x, y, z, from.yaw + turn * t)) {
                return false;
            }
        }
        return true;
    }

    /**
     * How far from the end of the route the ground autopilot starts skidding on a scripted drive, in blocks: as far out
     * as a skid from the cruise speed, in m/s, starts, or from the speed planned there if that's slower, but no further
     * than reach, from {@link #getSkidReach}.
     */
    static double getScriptedSkidDistance(SpeedProfile profile, double reach, double cruiseSpeed, double configured, double skidBraking) {
        double length = profile.distances[profile.distances.length - 1];
        double distance = Math.min(reach, getTriggerDistance(cruiseSpeed, configured, skidBraking));
        int index = Arrays.binarySearch(profile.distances, length - distance);
        index = index >= 0 ? index : Math.max(0, -index - 2);
        return Math.min(distance, getTriggerDistance(profile.speeds[index], configured, skidBraking));
    }

    /**
     * How far from where it stops the skid starts, at the speed in m/s, in blocks: the distance the pack set if it set
     * one, else as far as braking at the skid's rate takes, and a little more, within {@link #MIN_TRIGGER_DISTANCE}
     * and {@link #MAX_TRIGGER_DISTANCE}.
     */
    static double getTriggerDistance(double speed, double configured, double skidBraking) {
        if (configured > 0) {
            return configured;
        }
        double braking = Math.max(MIN_TRIGGER_BRAKING, skidBraking);
        return Math.max(MIN_TRIGGER_DISTANCE, Math.min(MAX_TRIGGER_DISTANCE, speed * speed / (2.0 * braking) * TRIGGER_MARGIN));
    }
}
