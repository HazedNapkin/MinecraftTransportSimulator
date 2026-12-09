package minecrafttransportsimulator.systems.navigation;

import java.util.Arrays;
import java.util.List;

import minecrafttransportsimulator.systems.navigation.VehicleShape.ShapeBox;

/**
 * Has a vehicle driving a route give way to something that's got in its way: a person, an animal, another vehicle.
 * Whoever drives the route looks ahead along it each tick, as far as it takes to stop plus a margin, with
 * {@link #findBlocked}, and tells this what it found with {@link #update}.  While something's in the way the vehicle
 * waits: it brakes to stop short of it, by {@link Settings#stopGap}, and holds there.  Once the way's been clear a
 * moment it carries on along the route.  If it's waited too long in all, it gives up, and what drives it decides
 * what that means.
 * <p>
 * It knows nothing of what's in the way, or of the vehicle but its shape, so it can be tested on its own, and used by
 * anything that drives a route.  Make one for each route.
 *
 * @author HazedNapkin
 */
public final class GiveWay {
    /**Whether the vehicle carries on along the route, waits for its way to clear, or has waited too long.**/
    public enum State {
        CLEAR,
        WAITING,
        GAVE_UP
    }

    public static final class Settings {
        /**
         * How much further than full brakes would stop it in to look ahead, in blocks, on top of the stop gap.  It
         * lets it slow more gently than full brakes, and covers the tick or two before the brakes act.
         */
        public double lookaheadMargin = 3;
        /**How far short of touching what's in the way to stop, in blocks.**/
        public double stopGap = 1;
        /**How long the way must be clear before it carries on, in ticks, so it doesn't set off and stop again as something steps in and out of its way.**/
        public int clearTicks = 10;
        /**The longest it waits in all on one route before giving up, in ticks.**/
        public int maxWaitTicks = 20 * 20;
    }

    private final Settings settings;
    private boolean waiting;
    private boolean gaveUp;
    private int waitedTicks;
    private int clearFor;
    /**How far ahead it was looking when it started waiting, which it keeps looking as it slows, so it doesn't lose sight of what it's waiting for.**/
    private double waitLookahead;
    /**Where along the route it's stopping, in blocks from its start.**/
    private double stopAt;

    public GiveWay(Settings settings) {
        this.settings = settings;
    }

    /**
     * How far ahead along the route to look for things in the way, in blocks, for a vehicle that full brakes would stop
     * in the stopping distance.  While waiting, never less than it was looking when it started.
     */
    public double getLookahead(double stoppingDistance) {
        double lookahead = stoppingDistance + settings.stopGap + settings.lookaheadMargin;
        return waiting ? Math.max(lookahead, waitLookahead) : lookahead;
    }

    /**
     * Works out what to do this tick.  blockedAt is where along the route, in blocks from its start, the vehicle would
     * first touch something in the way, as {@link #findBlocked} gives it, or -1 if nothing's in the way.  along is where
     * along the route the vehicle is, and lookahead how far ahead was looked.
     */
    public State update(double blockedAt, double along, double lookahead) {
        if (gaveUp) {
            return State.GAVE_UP;
        }
        if (blockedAt >= 0) {
            if (!waiting) {
                waiting = true;
                waitLookahead = lookahead;
            }
            clearFor = 0;
            stopAt = Math.max(along, blockedAt - settings.stopGap);
        } else if (waiting && ++clearFor >= settings.clearTicks) {
            waiting = false;
            clearFor = 0;
        }
        if (!waiting) {
            return State.CLEAR;
        }
        if (++waitedTicks > settings.maxWaitTicks) {
            gaveUp = true;
            return State.GAVE_UP;
        }
        return State.WAITING;
    }

    /**While waiting, how far on from along it should stop, in blocks: short of what's in the way, or where it is if it's already past there.**/
    public double getStopDistance(double along) {
        return Math.max(0, stopAt - along);
    }

    /**How long it's waited in all, in ticks.**/
    public int getWaitedTicks() {
        return waitedTicks;
    }

    /**
     * Where along the route, in blocks from its start, a vehicle of the shape driving it on from along would first
     * come within radius of something of the height standing at x, y, z, looking no further on than lookahead; or -1
     * if it wouldn't.  The distances are how far along the route each pose is, as {@link SpeedProfile#distances}.
     * Something it's already touching is at along.
     */
    public static double findBlocked(Route route, double[] distances, VehicleShape shape, double along, double lookahead, double x, double y, double z, double radius, double height) {
        List<Route.Pose> poses = route.poses;
        //Start from the pose it's at or just past.
        int i = Arrays.binarySearch(distances, along);
        i = i >= 0 ? i : Math.max(0, -i - 2);
        double end = along + lookahead;
        double reach = shape.radius() + radius;
        for (; i < poses.size() && distances[i] <= end; ++i) {
            Route.Pose pose = poses.get(i);
            double dx = x - pose.x;
            double dz = z - pose.z;
            if (dx * dx + dz * dz < reach * reach && touches(shape, pose, x, y, z, radius, height)) {
                return Math.max(along, distances[i]);
            }
        }
        return -1;
    }

    /**True if the vehicle of the shape at the pose comes within radius, across the ground, of something of the height standing at x, y, z.**/
    private static boolean touches(VehicleShape shape, Route.Pose pose, double x, double y, double z, double radius, double height) {
        double sin = Math.sin(Math.toRadians(pose.yaw));
        double cos = Math.cos(Math.toRadians(pose.yaw));
        for (ShapeBox box : shape.boxes) {
            if (y >= pose.y + box.high || y + height <= pose.y + box.low) {
                continue;
            }
            //Boxes stay square to the world as the vehicle turns, only their centers move.
            double centerX = pose.x + box.x * cos + box.z * sin;
            double centerZ = pose.z - box.x * sin + box.z * cos;
            double outX = Math.max(0, Math.abs(x - centerX) - box.radius);
            double outZ = Math.max(0, Math.abs(z - centerZ) - box.radius);
            if (outX * outX + outZ * outZ < radius * radius) {
                return true;
            }
        }
        return false;
    }
}
