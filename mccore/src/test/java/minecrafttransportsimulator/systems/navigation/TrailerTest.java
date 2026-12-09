package minecrafttransportsimulator.systems.navigation;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.List;

import org.junit.Test;

import minecrafttransportsimulator.baseclasses.RotationMatrix;

/**
 * Checks {@link Trailer}: where a trailer stands lined up, that it follows as MTS tows it, that the turn radius it
 * gives keeps it cutting in no more than asked, and that a route it doesn't follow cleanly is found out.
 *
 * @author HazedNapkin
 */
public class TrailerTest {
    /**A trailer the size of the test car, hitched a block behind the towing vehicle's origin, its hookup the length ahead of its own.**/
    private static Trailer trailer(double length) {
        return new Trailer(TestShapes.car(), 0, -1, 0, length, false, 0);
    }

    @Test
    public void standsLinedUpBehind() {
        double[] linedUp = trailer(3).getLinedUp(10, 20, 0);
        assertEquals(10, linedUp[0], 1e-9);
        assertEquals(16, linedUp[1], 1e-9);
        assertEquals(0, linedUp[2], 1e-9);
        //Facing along +x, behind is towards -x.
        linedUp = trailer(3).getLinedUp(10, 20, 90);
        assertEquals(6, linedUp[0], 1e-9);
        assertEquals(20, linedUp[1], 1e-9);
        //A rigid hitch holds it at its own yaw, like a car carried backwards.
        linedUp = new Trailer(TestShapes.car(), 0, -1, 0, -2, true, 180).getLinedUp(0, 0, 0);
        assertEquals(-3, linedUp[1], 1e-9);
        assertEquals(180, Math.abs(RotationMatrix.clampAngle(linedUp[2])), 1e-9);
    }

    @Test
    public void settlesBehindOnAStraight() {
        Trailer trailer = trailer(4);
        double[] start = trailer.getLinedUp(0, 0, 30);
        Trailer.Follower follower = trailer.follow(0, 0, 0, start[0], start[1], 30);
        for (int i = 1; i <= 200; ++i) {
            follower.step(0, i * 0.2, 0);
        }
        assertEquals(0, follower.yaw, 0.1);
        assertEquals(0, follower.x, 0.01);
        //The hookup stays on the hitch.
        assertEquals(40 - 1 - 4, follower.z, 0.01);
    }

    @Test
    public void cutsInAsMuchAsATurnOfTheRadiusItGives() {
        for (double length : new double[] { 3, 6, 9.5 }) {
            Trailer trailer = new Trailer(TestShapes.car(), 0, 0, 0, length, false, 0);
            double radius = trailer.getTurnRadius(1.5);
            //Round and round a circle about (radius, 0), turning left, in steps short enough to turn as smoothly as a real one.
            Trailer.Follower follower = trailer.follow(0, 0, 0);
            double step = 0.05 / radius;
            for (double angle = step; angle < 8 * Math.PI; angle += step) {
                follower.step(radius - radius * Math.cos(angle), radius * Math.sin(angle), Math.toDegrees(angle));
            }
            double cutIn = radius - Math.hypot(follower.x - radius, follower.z);
            assertEquals("cut in for a hookup " + length + " out", 1.5, cutIn, 0.05);
        }
        assertEquals(0, new Trailer(TestShapes.car(), 0, -1, 0, 3, true, 0).getTurnRadius(1.5), 0);
    }

    /**A left turn of the radius through the angle, from the origin facing +z, after a straight of the length, poses half a block apart.**/
    private static Route turn(double straight, double radius, double degrees) {
        List<Route.Pose> poses = new ArrayList<>();
        for (double along = 0; along < straight; along += 0.5) {
            poses.add(new Route.Pose(0.5, 0, 0.5 + along, 0, 0));
        }
        double step = 0.5 / radius;
        for (double angle = 0; angle <= Math.toRadians(degrees) + 1e-9; angle += step) {
            poses.add(new Route.Pose(0.5 + radius - radius * Math.cos(angle), 0, 0.5 + straight + radius * Math.sin(angle), Math.toDegrees(angle), 1 / radius));
        }
        return new Route(poses, true, null);
    }

    @Test
    public void routeCheckFindsTheTrailerCuttingACorner() {
        Trailer trailer = trailer(6);
        Route route = turn(10, 8, 180);
        FakeTerrain terrain = FakeTerrain.flat(40);
        assertEquals(-1, trailer.findMisfit(route, new PoseChecker(new TerrainMap(terrain), trailer.shape), 1, 1, 90));

        //A pillar where the trailer is late in the turn, inside where the towing vehicle went.
        Trailer.Follower follower = trailer.follow(0.5, 0.5, 0);
        int late = route.poses.size() - 10;
        for (int i = 1; i <= late; ++i) {
            Route.Pose pose = route.poses.get(i);
            follower.step(pose.x, pose.z, pose.yaw);
        }
        int pillarX = (int) Math.floor(follower.x);
        int pillarZ = (int) Math.floor(follower.z);
        terrain.fill(pillarX, 0, pillarZ, pillarX, 3, pillarZ);
        PoseChecker towing = new PoseChecker(new TerrainMap(terrain), TestShapes.car());
        for (Route.Pose pose : route.poses) {
            assertTrue("the towing vehicle clears the pillar", towing.canDrive(pose.x, pose.y, pose.z, pose.yaw));
        }
        int misfit = trailer.findMisfit(route, new PoseChecker(new TerrainMap(terrain), trailer.shape), 1, 1, 90);
        assertTrue("found the trailer hitting it, at " + misfit, misfit > 0 && misfit <= late + 4);
    }

    @Test
    public void routeCheckFindsTooSharpAnAngle() {
        //A long trailer on a tight turn swings round further than the hitch allows.
        Trailer trailer = trailer(9.5);
        Route route = turn(4, 5, 180);
        assertTrue(trailer.findMisfit(route, new PoseChecker(new TerrainMap(FakeTerrain.flat(40)), trailer.shape), 1, 1, 60) > 0);
    }

    @Test
    public void shapeWithTrailerHasBothLinedUp() {
        VehicleShape car = TestShapes.car();
        VehicleShape both = car.withTrailer(trailer(3));
        //The trailer's origin is 4 behind, and it reaches 2 behind that.
        assertEquals(6, both.back, 1e-9);
        assertEquals(car.front, both.front, 1e-9);
        assertEquals(car.side, both.side, 1e-9);
        assertEquals(car.bottom, both.bottom, 1e-9);
        assertEquals(car.supports.size() * 2, both.supports.size());
        assertTrue(both.bodyLength >= car.bodyLength + 4);
    }
}
