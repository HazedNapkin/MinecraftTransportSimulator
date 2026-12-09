package minecrafttransportsimulator.systems.navigation;

import static org.junit.Assert.assertEquals;

import org.junit.Test;

/**
 * Checks {@link GiveWay}: that it finds what's in a vehicle's way along its route and nothing else, and that it waits,
 * carries on and gives up when it should.
 *
 * @author HazedNapkin
 */
public class GiveWayTest {
    private static final double RADIUS = 0.3;
    private static final double HEIGHT = 1.8;
    private static final VehicleShape CAR = TestShapes.car();
    /**Straight ahead along +Z from 0.5, 0.5 for 40 blocks.**/
    private static final Route ROUTE = PathSmootherTest.route(new double[] { 40, 0 });
    private static final double[] DISTANCES = getDistances(ROUTE);

    private static double[] getDistances(Route route) {
        double[] distances = new double[route.poses.size()];
        for (int i = 1; i < distances.length; ++i) {
            Route.Pose last = route.poses.get(i - 1);
            Route.Pose pose = route.poses.get(i);
            distances[i] = distances[i - 1] + Math.hypot(pose.x - last.x, pose.z - last.z);
        }
        return distances;
    }

    private static double findBlocked(double along, double lookahead, double x, double y, double z) {
        return GiveWay.findBlocked(ROUTE, DISTANCES, CAR, along, lookahead, x, y, z, RADIUS, HEIGHT);
    }

    @Test
    public void findsWhatsInTheWayAhead() {
        //The car reaches 2 in front of its origin, so it first comes within the radius when its origin is 2.3 short.
        assertEquals(10.5 - 0.5 - CAR.front - RADIUS, findBlocked(0, 20, 0.5, 0, 10.5), 0.5);
        //Only as far as it looks.
        assertEquals(-1, findBlocked(0, 5, 0.5, 0, 10.5), 0);
        //Not what it's already past.
        assertEquals(-1, findBlocked(15, 20, 0.5, 0, 10.5), 0);
        //Something it's touching now is in its way right where it is.
        assertEquals(4, findBlocked(4, 20, 0.5, 0, 6.5), 1e-9);
    }

    @Test
    public void ignoresWhatsBesideOrAboveTheWay() {
        assertEquals(-1, findBlocked(0, 20, 0.5 + CAR.side + RADIUS + 0.1, 0, 10.5), 0);
        assertEquals(-1, findBlocked(0, 20, 0.5 - CAR.side - RADIUS - 0.1, 0, 10.5), 0);
        assertEquals(-1, findBlocked(0, 20, 0.5, CAR.top + 1, 10.5), 0);
        //Just touching the side still counts.
        assertEquals(10.5 - 0.5 - CAR.front - RADIUS, findBlocked(0, 20, 0.5 + CAR.side + RADIUS - 0.1, 0, 10.5), 0.5);
    }

    @Test
    public void waitsUntilClearThenCarriesOn() {
        GiveWay.Settings settings = new GiveWay.Settings();
        GiveWay giveWay = new GiveWay(settings);
        assertEquals(GiveWay.State.CLEAR, giveWay.update(-1, 0, 10));
        assertEquals(GiveWay.State.WAITING, giveWay.update(8, 0, 10));
        assertEquals(8 - settings.stopGap - 2, giveWay.getStopDistance(2), 1e-9);
        //It keeps looking as far as it was as it slows.
        assertEquals(10, giveWay.getLookahead(1), 1e-9);
        for (int i = 1; i < settings.clearTicks; ++i) {
            assertEquals(GiveWay.State.WAITING, giveWay.update(-1, 5, 10));
            //Still stopping where it was going to.
            assertEquals(8 - settings.stopGap - 5, giveWay.getStopDistance(5), 1e-9);
        }
        assertEquals(GiveWay.State.CLEAR, giveWay.update(-1, 5, 10));
        assertEquals(settings.clearTicks, giveWay.getWaitedTicks());
        assertEquals(1 + settings.stopGap + settings.lookaheadMargin, giveWay.getLookahead(1), 1e-9);
    }

    @Test
    public void givesUpAfterWaitingTooLongInAll() {
        GiveWay.Settings settings = new GiveWay.Settings();
        GiveWay giveWay = new GiveWay(settings);
        int ticks = 0;
        GiveWay.State state = GiveWay.State.CLEAR;
        //Stepping in and out of the way doesn't start the wait afresh.
        while (state != GiveWay.State.GAVE_UP && ticks < 10 * settings.maxWaitTicks) {
            boolean blocked = ticks % (4 * settings.clearTicks) < settings.clearTicks;
            state = giveWay.update(blocked ? 8 : -1, 0, 10);
            ++ticks;
        }
        assertEquals(GiveWay.State.GAVE_UP, state);
        assertEquals(settings.maxWaitTicks + 1, giveWay.getWaitedTicks());
        assertEquals(GiveWay.State.GAVE_UP, giveWay.update(-1, 0, 10));
    }
}
