package minecrafttransportsimulator.systems.summoning;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import minecrafttransportsimulator.baseclasses.Point3D;
import minecrafttransportsimulator.baseclasses.RotationMatrix;
import minecrafttransportsimulator.systems.navigation.FakeTerrain;
import minecrafttransportsimulator.systems.navigation.HybridSearch;
import minecrafttransportsimulator.systems.navigation.Medium;
import minecrafttransportsimulator.systems.navigation.PoseChecker;
import minecrafttransportsimulator.systems.navigation.Route;
import minecrafttransportsimulator.systems.navigation.TerrainMap;
import minecrafttransportsimulator.systems.navigation.TestShapes;
import minecrafttransportsimulator.systems.navigation.VehicleKinematics;

public class RoutePlannerTest {
    private static final Point3D PLAYER = new Point3D(0.5, 0, 0.5);
    private static final VehicleKinematics KINEMATICS = new VehicleKinematics(2.6, 0.35, 0, false);

    private static RoutePlanner plan(FakeTerrain terrain, Point3D player, Route.Pose start) {
        return plan(terrain, player, start, false);
    }

    private static RoutePlanner plan(FakeTerrain terrain, Point3D player, Route.Pose start, boolean allowReverse) {
        RoutePlanner.Settings settings = new RoutePlanner.Settings();
        settings.allowReverse = allowReverse;
        RoutePlanner planner = new RoutePlanner(new PoseChecker(new TerrainMap(terrain), TestShapes.car()), KINEMATICS, settings, player, 0);
        if (start != null) {
            planner.setStart(start.x, start.y, start.z, start.yaw);
        }
        planner.finish();
        return planner;
    }

    /**Checks the route is one the vehicle can drive, and returns it.**/
    private static Route checkDrivable(FakeTerrain terrain, RoutePlanner planner) {
        Route route = planner.getRoute();
        assertNotNull(route);
        RoutePlanner.Settings settings = new RoutePlanner.Settings();
        PoseChecker checker = new PoseChecker(new TerrainMap(terrain), TestShapes.car());
        for (int i = 0; i < route.poses.size(); ++i) {
            Route.Pose pose = route.poses.get(i);
            assertTrue("fits at pose " + i, checker.canDrive(pose.x, pose.y, pose.z, pose.yaw));
            if (i > 0) {
                Route.Pose last = route.poses.get(i - 1);
                double spacing = Math.hypot(pose.x - last.x, pose.z - last.z);
                //Smoothing evens out the poses a little, so they may be a touch further apart than the search put them.
                assertTrue("spacing at pose " + i, spacing > 0.1 && spacing <= HybridSearch.SAMPLE_SPACING * 1.2);
                double turn = Math.toRadians(Math.abs(RotationMatrix.clampAngle(pose.yaw - last.yaw)));
                //Points are a chord apart, a touch shorter than the arc between them.
                assertTrue("turn at pose " + i, turn / spacing <= 1.01 / settings.turnRadius);
                assertTrue("step at pose " + i, pose.y - last.y <= settings.maxUp && last.y - pose.y <= settings.maxDown);
            }
        }
        //It ends exactly where it pulls up, having driven straight in.
        Route.Pose end = route.getEnd();
        assertEquals(route.goal.x, end.x, 1e-9);
        assertEquals(route.goal.z, end.z, 1e-9);
        assertEquals(route.goal.yaw, end.yaw, 1e-9);
        //The last 2 blocks of the run-in are always held straight; the start of it eases out of the last turn.
        Route.Pose runInStart = route.poses.get(route.poses.size() - 1 - 4);
        assertEquals(end.yaw, runInStart.yaw, 1e-9);
        if (route.placed) {
            Route.Pose start = route.getStart();
            assertTrue(checker.canPark(start.x, start.y, start.z, start.yaw));
            assertTrue(route.getLength() >= settings.summonDistance * 0.6);
            assertTrue(Math.hypot(start.x - PLAYER.x, start.z - PLAYER.z) >= settings.summonDistance / 2);
        }
        return route;
    }

    @Test
    public void arcsRetraceThemselves() {
        for (double curvature : new double[] { 0, 0.25, -0.25 }) {
            double[] back = HybridSearch.arc(3, 4, 30, curvature, -1.5);
            double[] forward = HybridSearch.arc(back[0], back[1], back[2], curvature, 1.5);
            assertEquals(3, forward[0], 1e-9);
            assertEquals(4, forward[1], 1e-9);
            assertEquals(30, forward[2], 1e-9);
        }
        //A quarter turn left at radius 4 from facing +Z ends 4 along and 4 to the left, which is +X, facing +X.
        double[] quarter = HybridSearch.arc(0, 0, 0, 0.25, 4 * Math.PI / 2);
        assertEquals(4, quarter[0], 1e-9);
        assertEquals(4, quarter[1], 1e-9);
        assertEquals(90, quarter[2], 1e-9);
    }

    @Test
    public void drivesInOnFlatGround() {
        FakeTerrain terrain = FakeTerrain.flat(60);
        RoutePlanner planner = plan(terrain, PLAYER, null);
        Route route = checkDrivable(terrain, planner);
        assertTrue(route.placed);
        assertNotNull(planner.getSpawnTargets());
    }

    @Test
    public void drivesInFromTheSummonDistanceInTheOpen() {
        //Nowhere to hide, so nothing should pull it nearer than the summon distance.
        FakeTerrain terrain = FakeTerrain.flat(60);
        Route route = checkDrivable(terrain, plan(terrain, PLAYER, null));
        assertTrue(route.placed);
        assertEquals(new RoutePlanner.Settings().summonDistance, route.getLength(), 4);
    }

    @Test
    public void findsTheWayOutOfAWalledYard() {
        //Walls 12 out all round the player, with one gap on the +X side.
        FakeTerrain terrain = FakeTerrain.flat(60).fill(-12, 0, -12, 12, 2, -12).fill(-12, 0, 12, 12, 2, 12).fill(-12, 0, -12, -12, 2, 12).fill(12, 0, -12, 12, 2, -4).fill(12, 0, 4, 12, 2, 12);
        Route route = checkDrivable(terrain, plan(terrain, PLAYER, null));
        //It starts outside the yard.
        Route.Pose start = route.getStart();
        assertTrue(Math.abs(start.x) > 12 || Math.abs(start.z) > 12);
    }

    @Test
    public void drivesUpTheHillToAPlayerOnTop() {
        //A hill stepping up a block every 3 blocks in towards the player, 4 steps high, with them on top.
        FakeTerrain terrain = FakeTerrain.flat(60);
        for (int step = 0; step < 4; ++step) {
            int edge = 16 - 3 * step;
            terrain.fill(-edge, step, -edge, edge, step, edge);
        }
        Point3D player = new Point3D(0.5, 4, 0.5);
        RoutePlanner planner = new RoutePlanner(new PoseChecker(new TerrainMap(terrain), TestShapes.car()), KINEMATICS, new RoutePlanner.Settings(), player, 0);
        planner.finish();
        Route route = planner.getRoute();
        assertNotNull(route);
        assertEquals(4, route.getEnd().y);
        assertTrue(route.getStart().y < route.getEnd().y);

        //A car whose wheels can't climb a block can't get up it.
        VehicleKinematics noClimb = new VehicleKinematics(KINEMATICS.getWheelbase(), 0.35, 0, false, 0);
        RoutePlanner.Settings settings = new RoutePlanner.Settings();
        planner = new RoutePlanner(new PoseChecker(new TerrainMap(terrain), TestShapes.car()), noClimb, settings, player, 0);
        planner.finish();
        assertEquals(0, settings.maxUp);
        assertNull(planner.getRoute());
    }

    @Test
    public void setsOffOutOfSight() {
        //A tall wall across the player's view, 14 blocks out, which hides what's behind it.
        FakeTerrain terrain = FakeTerrain.flat(60).fill(-10, 0, 14, 10, 6, 15);
        RoutePlanner planner = plan(terrain, PLAYER, null);
        Route route = checkDrivable(terrain, planner);
        Route.Pose start = route.getStart();
        PoseChecker checker = new PoseChecker(new TerrainMap(terrain), TestShapes.car());
        assertFalse(SpawnSelector.isVisible(checker, PLAYER, start.x, start.y, start.z));
    }

    @Test
    public void startsFromWhereANearbyVehicleIs() {
        FakeTerrain terrain = FakeTerrain.flat(60);
        Route.Pose start = new Route.Pose(-14.5, 0, 16.5, 90, 0);
        Route route = checkDrivable(terrain, plan(terrain, PLAYER, start));
        assertFalse(route.placed);
        assertTrue(Math.hypot(route.getStart().x - start.x, route.getStart().z - start.z) <= 1);
    }

    /**A dead-end alley 4 blocks wide running out along -x from the open ground at x = -14, closed at x = -31.**/
    static FakeTerrain alley() {
        return FakeTerrain.flat(60).fill(-31, 0, 14, -14, 2, 14).fill(-31, 0, 19, -14, 2, 19).fill(-31, 0, 14, -31, 2, 19);
    }

    /**A dead-end street 7 blocks wide, too narrow to turn round in, running out along -x from x = -10 to x = -51.**/
    static FakeTerrain narrowStreet() {
        return FakeTerrain.flat(60).fill(-51, 0, 10, -10, 2, 10).fill(-51, 0, 18, -10, 2, 18).fill(-51, 0, 10, -51, 2, 18);
    }

    private static void checkDirections(Route route) {
        int maxCusps = new HybridSearch.Settings().maxCusps;
        assertTrue("too many changes of direction", route.getCusps().size() <= maxCusps);
        //It always drives the run-in forward, so it pulls up facing the right way.
        assertFalse(route.getEnd().reverse);
        assertFalse(route.poses.get(route.poses.size() - 2).reverse);
    }

    @Test
    public void cantLeaveAnAlleyNoseInWithoutReversing() {
        FakeTerrain terrain = alley();
        Route.Pose start = new Route.Pose(-27.5, 0, 17, -90, 0);
        assertNull(plan(terrain, PLAYER, start, false).getRoute());
    }

    @Test
    public void backsOutOfAnAlleyItsNosedInto() {
        FakeTerrain terrain = alley();
        Route.Pose start = new Route.Pose(-27.5, 0, 17, -90, 0);
        Route route = checkDrivable(terrain, plan(terrain, PLAYER, start, true));
        checkDirections(route);
        assertTrue(route.getStart().reverse);
        assertFalse(route.getCusps().isEmpty());
        assertTrue(Math.hypot(route.getStart().x - start.x, route.getStart().z - start.z) <= 1);
    }

    @Test
    public void turnsRoundInAStreetTooNarrowToUTurn() {
        FakeTerrain terrain = narrowStreet();
        Route.Pose start = new Route.Pose(-40.5, 0, 14.5, -90, 0);
        assertNull(plan(terrain, PLAYER, start, false).getRoute());
        Route route = checkDrivable(terrain, plan(terrain, PLAYER, start, true));
        checkDirections(route);
        assertFalse(route.getCusps().isEmpty());
        //It turns round where it is rather than backing all the way out.
        assertTrue("backed " + route.getReverseLength(), route.getReverseLength() < 12);
    }

    @Test
    public void doesntReverseWhenItHasRoom() {
        FakeTerrain terrain = FakeTerrain.flat(60);
        Route.Pose start = new Route.Pose(-14.5, 0, 16.5, 90, 0);
        Route route = checkDrivable(terrain, plan(terrain, PLAYER, start, true));
        assertTrue(route.getCusps().isEmpty());
        assertFalse(route.getStart().reverse);
    }

    @Test
    public void placedVehiclesNeverReverse() {
        FakeTerrain terrain = narrowStreet();
        Route route = checkDrivable(terrain, plan(terrain, PLAYER, null, true));
        assertTrue(route.getCusps().isEmpty());
        assertEquals(0, route.getReverseLength(), 0);
    }

    @Test
    public void noRouteOutOfASealedYard() {
        FakeTerrain terrain = FakeTerrain.flat(60).fill(-12, 0, -12, 12, 2, -12).fill(-12, 0, 12, 12, 2, 12).fill(-12, 0, -12, -12, 2, 12).fill(12, 0, -12, 12, 2, 12);
        RoutePlanner planner = plan(terrain, PLAYER, null);
        assertNull(planner.getRoute());
        //There's still room by the player, to bring it straight there.
        assertFalse(planner.getGoals().isEmpty());
    }

    /**A boat planned to come to the player, on the terrain.**/
    private static RoutePlanner planBoat(FakeTerrain terrain, Point3D player) {
        RoutePlanner planner = new RoutePlanner(new PoseChecker(new TerrainMap(terrain, Medium.WATER), TestShapes.car()), KINEMATICS, new RoutePlanner.Settings(), player, 0);
        planner.finish();
        return planner;
    }

    @Test
    public void boatPullsUpAtTheBankNearestThePlayer() {
        //A lake from x = 6 on, its top level with the ground, the player 5 blocks from it looking along +Z.
        FakeTerrain terrain = FakeTerrain.flat(80).fillWater(6, -3, -80, 80, -1, 80);
        RoutePlanner planner = planBoat(terrain, PLAYER);
        Route route = planner.getRoute();
        assertNotNull(route);
        assertFalse(planner.hasNoWater());
        TerrainMap water = new TerrainMap(terrain, Medium.WATER);
        PoseChecker checker = new PoseChecker(water, TestShapes.car());
        for (Route.Pose pose : route.poses) {
            assertTrue("on the water at " + pose.x + "," + pose.z, checker.canDrive(pose.x, pose.y, pose.z, pose.yaw));
        }
        //Side on to the bank, a little out from it, by where the player comes down to it.
        Route.Pose end = route.getEnd();
        assertEquals(0, Math.abs(RotationMatrix.clampAngle(end.yaw)) % 180, 1);
        assertTrue("off the bank, " + end.x, end.x > 6 && end.x < 9);
        assertTrue("by the player, " + end.z, Math.abs(end.z - 0.5) < 3);
        //Hidden and about the summon distance off, still by the player.
        assertTrue(Math.hypot(route.getStart().x - PLAYER.x, route.getStart().z - PLAYER.z) > 15);
    }

    @Test
    public void boatWithNoWaterNearSaysSo() {
        RoutePlanner planner = planBoat(FakeTerrain.flat(80), PLAYER);
        assertNull(planner.getRoute());
        assertTrue(planner.hasNoWater());
        assertTrue(planner.getGoals().isEmpty());
    }

    @Test
    public void landPlanningIsTheSameWithWaterAboutForCars() {
        FakeTerrain terrain = FakeTerrain.flat(80).fillWater(6, -3, -80, 80, -1, 80);
        RoutePlanner planner = plan(terrain, PLAYER, null);
        assertFalse(planner.hasNoWater());
        for (Route.Pose pose : checkDrivable(terrain, planner).poses) {
            assertTrue("on land at " + pose.x, pose.x < 6);
        }
    }
}
