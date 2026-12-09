package minecrafttransportsimulator.systems.summoning;

import java.util.Collections;
import java.util.List;

import minecrafttransportsimulator.baseclasses.Point3D;
import minecrafttransportsimulator.systems.navigation.PoseChecker;
import minecrafttransportsimulator.systems.navigation.RouteGoal;
import minecrafttransportsimulator.systems.navigation.ShoreFinder;

/**
 * Finds where a vehicle pulls up by the player, a slice at a time: round the player, as {@link ArrivalPlanner} does,
 * or for a boat, which only drives on water, at the water's edge nearest them.  For a boat it first finds the nearest
 * shores the player can walk to ({@link ShoreFinder}), then where it pulls up round each in turn, nearest first, as if
 * the player stood there looking out over the water, until one has room.
 *
 * @author HazedNapkin
 */
final class ArrivalSearch {
    private final PoseChecker checker;
    private final ArrivalPlanner.Settings settings;
    private final double lookYaw;
    /**For a boat, what finds the shores, and the shores found and the next to try pulling up at.**/
    private ShoreFinder shoreFinder;
    private List<ShoreFinder.Shore> shores = Collections.emptyList();
    private int shoreIndex;
    /**Where the vehicle pulls up round, looking out which way, and what's finding where it pulls up there.**/
    private Point3D center;
    private double yaw;
    private ArrivalPlanner arrival;
    private boolean done;

    /**Finds where the vehicle the checker is for pulls up by the player, who's looking along the yaw, with the settings.**/
    ArrivalSearch(PoseChecker checker, ArrivalPlanner.Settings settings, Point3D player, double lookYaw) {
        this.checker = checker;
        this.settings = settings;
        this.lookYaw = lookYaw;
        if (checker.terrain.getMedium().onLand) {
            startArrival(player, lookYaw);
        } else {
            shoreFinder = new ShoreFinder(checker.terrain, new ShoreFinder.Settings(), player);
        }
    }

    /**Searches until it's done or maxNanos pass.  Returns true once it's done.**/
    boolean step(long maxNanos) {
        long startTime = System.nanoTime();
        while (!done) {
            long left = maxNanos - (System.nanoTime() - startTime);
            if (left <= 0) {
                break;
            }
            if (arrival == null) {
                if (shoreFinder.step(left)) {
                    shores = shoreFinder.getShores();
                    done = !startNextShore();
                }
            } else if (arrival.step(left)) {
                done = !arrival.getGoals().isEmpty() || !startNextShore();
            }
        }
        return done;
    }

    void finish() {
        while (!step(Long.MAX_VALUE)) {
        }
    }

    /**Where the vehicle could pull up, best first.  Empty if it fits nowhere, or there's no water for a boat.**/
    List<RouteGoal> getGoals() {
        return arrival != null ? arrival.getGoals() : Collections.<RouteGoal>emptyList();
    }

    /**What found where it pulls up, at the last place it looked, or null if a boat found no water to look at.**/
    ArrivalPlanner getArrival() {
        return arrival;
    }

    /**True once it's done, if it's for a boat and there's no water near enough the player that they can walk to.**/
    boolean hasNoWater() {
        return done && shoreFinder != null && shores.isEmpty();
    }

    /**Where the vehicle pulls up round: the player, or for a boat, the shore it's looking at.  Null until it's known.**/
    Point3D getCenter() {
        return center;
    }

    /**Which way the vehicle pulls up round {@link #getCenter()} is looked at from, as a yaw.**/
    double getYaw() {
        return yaw;
    }

    private void startArrival(Point3D center, double yaw) {
        this.center = center.copy();
        this.yaw = yaw;
        arrival = new ArrivalPlanner(checker, settings, center, yaw);
    }

    /**Starts looking where the vehicle pulls up at the next shore, if there's one left.  Returns false if there isn't.**/
    private boolean startNextShore() {
        if (shoreIndex >= shores.size()) {
            return false;
        }
        ShoreFinder.Shore shore = shores.get(shoreIndex++);
        //Someone in the water already looks out over it whichever way they look.
        startArrival(shore.point, Double.isNaN(shore.yaw) ? lookYaw : shore.yaw);
        return true;
    }
}
