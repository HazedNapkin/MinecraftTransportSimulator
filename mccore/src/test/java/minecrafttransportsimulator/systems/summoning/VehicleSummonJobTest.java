package minecrafttransportsimulator.systems.summoning;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import java.util.EnumSet;
import java.util.Set;
import java.util.UUID;
import java.util.function.BooleanSupplier;
import java.util.function.Consumer;
import java.util.function.Supplier;

import org.junit.Before;
import org.junit.Test;

import minecrafttransportsimulator.baseclasses.Point3D;
import minecrafttransportsimulator.baseclasses.RotationMatrix;
import minecrafttransportsimulator.systems.LanguageSystem;
import minecrafttransportsimulator.systems.LanguageSystem.LanguageEntry;
import minecrafttransportsimulator.systems.navigation.FakeTerrain;
import minecrafttransportsimulator.systems.navigation.GiveWay;
import minecrafttransportsimulator.systems.navigation.PoseChecker;
import minecrafttransportsimulator.systems.navigation.Route;
import minecrafttransportsimulator.systems.navigation.TerrainMap;
import minecrafttransportsimulator.systems.summoning.VehicleSummonJob.Phase;

/**
 * Runs {@link VehicleSummonJob} in a {@link FakeSummonWorld}, for ground vehicles and aircraft that fly in, through
 * each way a call can go and each way it can be cut off, and checks it always ends safe: the vehicle there exactly
 * once, parked with nothing held on or held in the air, and the player told what happened.
 *
 * @author HazedNapkin
 */
public class VehicleSummonJobTest {
    /**Search time a tick, in nanoseconds, as the manager gives one call on its own.**/
    private static final long BUDGET = 10_000_000;
    /**Longest any call here should take, in ticks.**/
    private static final int MAX_TICKS = 20 * 180;
    /**Far enough away to be placed rather than drive over, and near enough to drive over, in blocks.**/
    private static final double FAR = 100;
    private static final double NEAR = 15;
    /**How near the player a vehicle that's arrived should be, in blocks from its origin.**/
    private static final double ARRIVED_DISTANCE = 6;
    /**Half the width of the player, which no part of the vehicle may come within of where they stand.**/
    private static final double PLAYER_RADIUS = 0.3;
    /**How far ahead along its route the player steps into a vehicle's way, in blocks: further than it takes to stop.**/
    private static final double STEP_IN_AHEAD = 14;
    /**How much further from the player than a vehicle that drives in one that's put by them may be, in blocks.**/
    private static final double PLACEMENT_EXTRA = 4;

    /**One call, in its world, run a tick at a time.**/
    private static final class Call {
        final FakeSummonWorld world;
        final FakeSummonPlayer player;
        final UUID vehicleID;
        final VehicleSummonJob job;
        final Set<Phase> phasesSeen = EnumSet.noneOf(Phase.class);
        /**Search time it gets a tick, in nanoseconds.**/
        long budget = BUDGET;
        boolean done;

        Call(FakeSummonWorld world, FakeSummonPlayer player, FakeSummonVehicle vehicle) {
            this(world, player, vehicle, ArrivalMode.NORMAL);
        }

        Call(FakeSummonWorld world, FakeSummonPlayer player, FakeSummonVehicle vehicle, ArrivalMode mode) {
            this.world = world;
            this.player = player;
            this.vehicleID = vehicle.phoneID;
            this.job = new VehicleSummonJob(world, player.id, vehicleID, "test", mode);
        }

        /**Runs a server tick: the job's, then the world's.**/
        void tick() {
            assertFalse("ticked after it finished", done);
            done = job.tick(budget);
            if (!done) {
                phasesSeen.add(job.getPhase());
            }
            world.tick();
        }

        /**Runs ticks until the job finishes.**/
        void finish() {
            runUntil(() -> false);
            assertTrue("finished in time", done);
        }

        /**Runs ticks until the condition holds or the job finishes.  Returns true if the condition came first.**/
        boolean runUntil(BooleanSupplier condition) {
            for (int i = 0; i < MAX_TICKS && !done; ++i) {
                if (condition.getAsBoolean()) {
                    return true;
                }
                tick();
            }
            return false;
        }

        /**Runs ticks until the job reaches the phase, failing if it never does.**/
        void runTo(Phase phase) {
            assertTrue("reached " + phase, runUntil(() -> job.getPhase() == phase));
        }

        FakeSummonVehicle vehicle() {
            return world.get(vehicleID);
        }

        /**
         * Checks it's over and safe: the vehicle there once, parked, with nothing held on, and comes to rest and stays
         * there.  One cut off mid-drive stops on the parking brake from whatever speed it was doing.
         */
        void checkSafe() {
            assertEquals("vehicles", 1, world.count(vehicleID));
            FakeSummonVehicle vehicle = vehicle();
            assertTrue("parked", vehicle.isParked());
            assertFalse("still in reverse", vehicle.getGear() < 0);
            for (int i = 0; i < 100; ++i) {
                world.tick();
            }
            assertEquals("came to rest", 0, vehicle.getSpeed(), 0);
            double x = vehicle.getPosition().x;
            double z = vehicle.getPosition().z;
            for (int i = 0; i < 100; ++i) {
                world.tick();
            }
            assertEquals("moved once at rest", 0, Math.hypot(vehicle.getPosition().x - x, vehicle.getPosition().z - z), 0);
            assertTrue("still parked", vehicle.isParked());
        }

        double distanceToPlayer() {
            FakeSummonVehicle vehicle = vehicle();
            return Math.hypot(vehicle.getPosition().x - player.position.x, vehicle.getPosition().z - player.position.z);
        }
    }

    private static SummonScenarios.Vehicle car() {
        return SummonScenarios.vehicle("car");
    }

    @Before
    public void forgetDriving() {
        //What one test's drives learn mustn't change another's.
        VehicleSummonJob.forgetDriving();
    }

    /**Flat open ground with the player in the middle, and a car the distance away.**/
    private static Call openGround(double distance) {
        FakeSummonWorld world = new FakeSummonWorld(FakeTerrain.flat(150));
        FakeSummonPlayer player = world.addPlayer(0.5, 0, 0.5);
        FakeSummonVehicle vehicle = world.addVehicle(car(), distance + 0.5, 0.5, 0);
        return new Call(world, player, vehicle);
    }

    /**The player in a yard walled all round, with nowhere in, and a car the distance away outside.**/
    private static Call walledYard(double distance) {
        FakeTerrain terrain = FakeTerrain.flat(150);
        int size = 12;
        terrain.fill(-size, 0, -size, size, 3, -size).fill(-size, 0, size, size, 3, size).fill(-size, 0, -size, -size, 3, size).fill(size, 0, -size, size, 3, size);
        FakeSummonWorld world = new FakeSummonWorld(terrain);
        FakeSummonPlayer player = world.addPlayer(0.5, 0, 0.5);
        FakeSummonVehicle vehicle = world.addVehicle(car(), distance + 0.5, 0.5, 0);
        return new Call(world, player, vehicle);
    }

    /**The player in a narrow passage, too narrow for a car anywhere near them, open at both ends.**/
    private static Call narrowPassage() {
        FakeTerrain terrain = FakeTerrain.flat(150);
        int length = 9;
        terrain.fill(-10, 0, -length, -1, 3, length).fill(1, 0, -length, 10, 3, length);
        FakeSummonWorld world = new FakeSummonWorld(terrain);
        FakeSummonPlayer player = world.addPlayer(0.5, 0, 0.5);
        FakeSummonVehicle vehicle = world.addVehicle(car(), FAR + 0.5, 0.5, 0);
        return new Call(world, player, vehicle);
    }

    /**Runs a call until the vehicle has been driving a while, then jams it so it can't move.**/
    private static void jamWhileDriving(Call call) {
        call.runTo(Phase.DRIVE);
        for (int i = 0; i < 10; ++i) {
            call.tick();
        }
        call.vehicle().jammed = true;
    }

    private static void assertLastMessage(Call call, LanguageEntry expected) {
        assertEquals(expected.key, call.player.lastMessage() == null ? null : call.player.lastMessage().key);
    }

    //-----HOW A CALL GOES-----

    @Test
    public void farVehicleIsPlacedAndDrivesIn() {
        Call call = openGround(FAR);
        call.finish();
        assertEquals("teleports", 1, call.world.teleports);
        assertTrue("drove", call.phasesSeen.contains(Phase.DRIVE));
        assertEquals(LanguageSystem.INTERACT_PHONE_ONITSWAY.key, call.player.messages.get(0).key);
        assertLastMessage(call, LanguageSystem.INTERACT_PHONE_ARRIVED);
        assertTrue("near the player, " + call.distanceToPlayer(), call.distanceToPlayer() < ARRIVED_DISTANCE);
        call.checkSafe();
    }

    @Test
    public void nearbyVehicleDrivesOverWithoutTeleporting() {
        Call call = openGround(NEAR);
        call.finish();
        assertEquals("teleports", 0, call.world.teleports);
        assertLastMessage(call, LanguageSystem.INTERACT_PHONE_ARRIVED);
        assertTrue("near the player, " + call.distanceToPlayer(), call.distanceToPlayer() < ARRIVED_DISTANCE);
        call.checkSafe();
    }

    @Test
    public void unloadedVehicleIsLoadedAndComes() {
        FakeSummonWorld world = new FakeSummonWorld(FakeTerrain.flat(150));
        FakeSummonPlayer player = world.addPlayer(0.5, 0, 0.5);
        FakeSummonVehicle vehicle = world.addUnloadedVehicle(car(), FAR + 0.5, 0.5, 0);
        Call call = new Call(world, player, vehicle);
        call.finish();
        assertEquals(LanguageSystem.INTERACT_PHONE_CALLING.key, player.messages.get(0).key);
        assertLastMessage(call, LanguageSystem.INTERACT_PHONE_ARRIVED);
        call.checkSafe();
    }

    @Test
    public void noRouteTeleportsBesideThePlayer() {
        Call call = walledYard(FAR);
        call.finish();
        assertEquals("teleports", 1, call.world.teleports);
        assertFalse("drove", call.phasesSeen.contains(Phase.DRIVE));
        assertLastMessage(call, LanguageSystem.INTERACT_PHONE_NOWAYTELEPORT);
        assertTrue("near the player, " + call.distanceToPlayer(), call.distanceToPlayer() < ARRIVED_DISTANCE);
        call.checkSafe();
    }

    @Test
    public void nearbyVehicleWithNoRouteStaysPut() {
        //Outside the wall, but close enough to drive over rather than be placed.
        Call call = walledYard(20);
        call.finish();
        assertEquals("teleports", 0, call.world.teleports);
        assertLastMessage(call, LanguageSystem.INTERACT_PHONE_NOWAYFROMHERE);
        call.checkSafe();
    }

    @Test
    public void noRoomByThePlayerParksFurtherOut() {
        Call call = narrowPassage();
        call.finish();
        assertTrue("looked further out", call.phasesSeen.contains(Phase.FIND_SPOT));
        assertEquals("teleports", 1, call.world.teleports);
        assertLastMessage(call, LanguageSystem.INTERACT_PHONE_PARKEDCLOSEST);
        call.checkSafe();
    }

    @Test
    public void stuckReplansThenTeleports() {
        Call call = openGround(FAR);
        jamWhileDriving(call);
        call.finish();
        assertTrue("replanned", call.phasesSeen.contains(Phase.REPLAN));
        assertTrue("looked for a spot", call.phasesSeen.contains(Phase.FIND_SPOT));
        assertEquals("teleports", 2, call.world.teleports);
        assertLastMessage(call, LanguageSystem.INTERACT_PHONE_STUCKTELEPORT);
        assertTrue("near the player, " + call.distanceToPlayer(), call.distanceToPlayer() < ARRIVED_DISTANCE + PLACEMENT_EXTRA);
        call.checkSafe();
    }

    @Test
    public void stuckVehicleIsHeldWhileItReplans() {
        Call call = openGround(FAR);
        jamWhileDriving(call);
        call.runTo(Phase.REPLAN);
        call.vehicle().jammed = false;
        int replanTicks = 0;
        while (!call.done && call.job.getPhase() == Phase.REPLAN) {
            FakeSummonVehicle vehicle = call.vehicle();
            assertTrue("parking brake while replanning", vehicle.hasParkingBrake());
            assertEquals(0, vehicle.throttle, 0);
            assertFalse("still driven while replanning", vehicle.isMarkedDriving());
            call.tick();
            ++replanTicks;
        }
        assertTrue("replanned", replanTicks > 0);
        assertEquals("drives on", Phase.DRIVE, call.job.getPhase());
        assertFalse("parking brake let go of", call.vehicle().hasParkingBrake());
        call.finish();
        assertLastMessage(call, LanguageSystem.INTERACT_PHONE_ARRIVED);
        call.checkSafe();
    }

    @Test
    public void nearbyVehicleStuckStaysPut() {
        Call call = openGround(NEAR + 10);
        jamWhileDriving(call);
        call.finish();
        assertTrue("replanned", call.phasesSeen.contains(Phase.REPLAN));
        assertEquals("teleports", 0, call.world.teleports);
        assertLastMessage(call, LanguageSystem.INTERACT_PHONE_STUCK);
        call.vehicle().jammed = false;
        call.checkSafe();
    }

    //-----THE CALLER IN THE WAY-----

    /**
     * Runs a call until the vehicle's driving in, then moves the player onto its route the distance ahead of it.
     * Returns where they were.
     */
    private static Point3D stepIntoTheWay(Call call, double ahead) {
        return stepIntoTheWay(call, Phase.DRIVE, 10, ahead);
    }

    /**
     * As {@link #stepIntoTheWay(Call, double)}, once the call has been driving in the phase for the ticks, for the
     * arrival modes that drive in their own.
     */
    private static Point3D stepIntoTheWay(Call call, Phase driving, int ticks, double ahead) {
        call.runTo(driving);
        for (int i = 0; i < ticks; ++i) {
            call.tick();
        }
        Route route = call.job.getRoute();
        Point3D position = call.vehicle().getPosition();
        int nearest = 0;
        for (int i = 0; i < route.poses.size(); ++i) {
            Route.Pose pose = route.poses.get(i);
            if (Math.hypot(pose.x - position.x, pose.z - position.z) < Math.hypot(route.poses.get(nearest).x - position.x, route.poses.get(nearest).z - position.z)) {
                nearest = i;
            }
        }
        int index = nearest + (int) Math.round(ahead / 0.5);
        assertTrue("route long enough to step into: " + route.poses.size() + " poses, stepping in at " + index, index < route.poses.size() - 10);
        Route.Pose pose = route.poses.get(index);
        Point3D from = call.player.position.copy();
        call.player.position.set(pose.x, pose.y, pose.z);
        return from;
    }

    /**How near the player any part of the vehicle is, across the ground.**/
    private static double nearestToPlayer(Call call) {
        FakeSummonVehicle vehicle = call.vehicle();
        ArrivalPlanner gaps = new ArrivalPlanner(new PoseChecker(new TerrainMap(call.world.terrain), vehicle.type.shape), new ArrivalPlanner.Settings(), call.player.position, 0);
        return gaps.getNearestDistance(vehicle.getPosition().x, vehicle.getPosition().z, vehicle.getYaw());
    }

    @Test
    public void callerSteppingIntoTheWayIsWaitedFor() {
        Call call = openGround(FAR);
        Point3D from = stepIntoTheWay(call, STEP_IN_AHEAD);
        int messages = call.player.messages.size();
        double nearest = Double.MAX_VALUE;
        for (int i = 0; i < 20 * 8; ++i) {
            call.tick();
            assertFalse("finished while they were in the way", call.done);
            nearest = Math.min(nearest, nearestToPlayer(call));
        }
        assertEquals("waiting", Phase.DRIVE, call.job.getPhase());
        assertEquals("stopped", 0, call.vehicle().getSpeed(), 0.05);
        assertTrue("came " + nearest + " from them", nearest > PLAYER_RADIUS);
        assertEquals("told them anything", messages, call.player.messages.size());
        //They step back out of the way.  It carries on and pulls up by them.
        call.player.position.set(from.x, from.y, from.z);
        call.finish();
        assertEquals("teleports", 1, call.world.teleports);
        assertLastMessage(call, LanguageSystem.INTERACT_PHONE_ARRIVED);
        assertTrue("near the player, " + call.distanceToPlayer(), call.distanceToPlayer() < ARRIVED_DISTANCE);
        call.checkSafe();
    }

    @Test
    public void callerStayingInTheWayStopsTheCall() {
        Call call = openGround(FAR);
        stepIntoTheWay(call, STEP_IN_AHEAD);
        double[] nearest = { Double.MAX_VALUE };
        int[] ticks = { 0 };
        call.runUntil(() -> {
            nearest[0] = Math.min(nearest[0], nearestToPlayer(call));
            ++ticks[0];
            return false;
        });
        assertTrue("finished", call.done);
        assertTrue("waited " + ticks[0] + " ticks", ticks[0] > new GiveWay.Settings().maxWaitTicks);
        assertTrue("came " + nearest[0] + " from them", nearest[0] > PLAYER_RADIUS);
        assertLastMessage(call, LanguageSystem.INTERACT_PHONE_BLOCKED);
        call.checkSafe();
    }

    @Test
    public void callerSteppingInRightInFrontIsNotRunOver() {
        //Closer than it can stop from full speed: it stops as soon as it can, and mustn't count it as arriving.
        Call call = openGround(FAR);
        stepIntoTheWay(call, 4);
        call.finish();
        assertLastMessage(call, LanguageSystem.INTERACT_PHONE_BLOCKED);
        call.checkSafe();
    }

    //-----OTHER THINGS IN THE WAY-----

    /**
     * Runs a call until the vehicle's driving in, then puts something the size of a cow, 0.9 across and 1.4 high, the
     * distance ahead along its route, offset to its left by the offset.  Returns its box, which the test can move.
     */
    private static double[] putInTheWay(Call call, double ahead, double offset) {
        call.runTo(Phase.DRIVE);
        for (int i = 0; i < 10; ++i) {
            call.tick();
        }
        Route route = call.job.getRoute();
        Point3D position = call.vehicle().getPosition();
        int nearest = 0;
        for (int i = 0; i < route.poses.size(); ++i) {
            Route.Pose pose = route.poses.get(i);
            if (Math.hypot(pose.x - position.x, pose.z - position.z) < Math.hypot(route.poses.get(nearest).x - position.x, route.poses.get(nearest).z - position.z)) {
                nearest = i;
            }
        }
        int index = nearest + (int) Math.round(ahead / 0.5);
        assertTrue("route long enough to put something in", index < route.poses.size() - 10);
        Route.Pose pose = route.poses.get(index);
        double x = pose.x + Math.cos(Math.toRadians(pose.yaw)) * offset;
        double z = pose.z - Math.sin(Math.toRadians(pose.yaw)) * offset;
        double[] thing = { x - 0.45, pose.y, z - 0.45, x + 0.45, pose.y + 1.4, z + 0.45 };
        call.world.things.add(thing);
        return thing;
    }

    /**Moves the thing's box across the ground by the offset.**/
    private static void move(double[] thing, double dx, double dz) {
        thing[0] += dx;
        thing[3] += dx;
        thing[2] += dz;
        thing[5] += dz;
    }

    /**True if any part of the vehicle overlaps the thing's box.**/
    private static boolean touches(Call call, double[] thing) {
        FakeSummonVehicle vehicle = call.vehicle();
        if (vehicle == null) {
            //Mid-teleport.
            return false;
        }
        Route here = new Route(java.util.Collections.singletonList(new Route.Pose(vehicle.getPosition().x, (int) Math.floor(thing[1]), vehicle.getPosition().z, vehicle.getYaw(), 0)), false, null);
        return GiveWay.findBlocked(here, new double[] { 0 }, vehicle.type.shape, 0, 0, thing[0], thing[1], thing[2], thing[3], thing[4], thing[5], 1e-3) >= 0;
    }

    @Test
    public void somethingCrossingTheRoadIsWaitedFor() {
        Call call = openGround(FAR);
        int queriesBefore = call.world.obstacleQueries;
        //It wanders across from 2 blocks to the left to 3 to the right, at a walk.
        double[] thing = putInTheWay(call, STEP_IN_AHEAD, 2);
        Route.Pose pose = call.job.getRoute().poses.get(0);
        double rightX = -Math.cos(Math.toRadians(pose.yaw)) * 0.05;
        double rightZ = Math.sin(Math.toRadians(pose.yaw)) * 0.05;
        int messages = call.player.messages.size();
        boolean[] touched = { false };
        double[] slowest = { Double.MAX_VALUE };
        int[] ticks = { 0 };
        call.runUntil(() -> {
            if (ticks[0]++ < 100) {
                move(thing, rightX, rightZ);
            }
            touched[0] |= touches(call, thing);
            if (ticks[0] > 10 && ticks[0] < 60) {
                slowest[0] = Math.min(slowest[0], call.vehicle().getSpeed());
            }
            return false;
        });
        assertTrue("finished", call.done);
        assertFalse("ran into it", touched[0]);
        assertTrue("didn't stop for it, slowest " + slowest[0], slowest[0] < 0.1);
        assertEquals("told them anything but arriving", messages + 1, call.player.messages.size());
        assertLastMessage(call, LanguageSystem.INTERACT_PHONE_ARRIVED);
        assertTrue("near the player, " + call.distanceToPlayer(), call.distanceToPlayer() < ARRIVED_DISTANCE);
        assertEquals("teleports", 1, call.world.teleports);
        //It asks the world what's in its way only every few ticks.
        assertTrue("asked " + (call.world.obstacleQueries - queriesBefore) + " times in " + call.world.time + " ticks", call.world.obstacleQueries - queriesBefore <= call.world.time / VehicleSummonJob.OBSTACLE_CHECK_INTERVAL + 1);
        call.checkSafe();
    }

    @Test
    public void somethingStayingInTheRoadIsTreatedAsStuck() {
        //It waits, then replans round the stationary obstacle and arrives without needing a fallback teleport.
        Call call = openGround(FAR);
        double[] thing = putInTheWay(call, STEP_IN_AHEAD, 0);
        boolean[] touched = { false };
        call.runUntil(() -> {
            touched[0] |= touches(call, thing);
            return false;
        });
        assertTrue("finished", call.done);
        assertFalse("ran into it", touched[0]);
        assertTrue("replanned", call.phasesSeen.contains(Phase.REPLAN));
        assertLastMessage(call, LanguageSystem.INTERACT_PHONE_ARRIVED);
        assertEquals("teleports", 1, call.world.teleports);
        call.checkSafe();
    }

    @Test
    public void nearbyVehicleWithSomethingStayingInTheRoadStaysPut() {
        //On open ground a nearby vehicle can replan round the stationary obstacle and arrive without teleporting.
        Call call = openGround(NEAR + 10);
        double[] thing = putInTheWay(call, 8, 0);
        boolean[] touched = { false };
        call.runUntil(() -> {
            touched[0] |= touches(call, thing);
            return false;
        });
        assertTrue("finished", call.done);
        assertFalse("ran into it", touched[0]);
        assertEquals("teleports", 0, call.world.teleports);
        assertLastMessage(call, LanguageSystem.INTERACT_PHONE_ARRIVED);
        call.checkSafe();
    }

    @Test
    public void anotherPlayerInTheRoadIsWaitedFor() {
        Call call = openGround(FAR);
        double[] spot = putInTheWay(call, STEP_IN_AHEAD, 0);
        call.world.things.clear();
        FakeSummonPlayer other = call.world.addPlayer((spot[0] + spot[3]) / 2, spot[1], (spot[2] + spot[5]) / 2);
        for (int i = 0; i < 20 * 5; ++i) {
            call.tick();
            assertFalse("finished while they were in the way", call.done);
        }
        assertEquals("stopped", 0, call.vehicle().getSpeed(), 0.05);
        other.position.set(other.position.x + 10, other.position.y, other.position.z);
        call.finish();
        assertLastMessage(call, LanguageSystem.INTERACT_PHONE_ARRIVED);
        call.checkSafe();
    }

    //-----BLOCKS PUT IN THE WAY-----

    /**A car far away on flat open ground, placed 60 blocks out to drive in, so there's a long way to put a block on.**/
    private static Call longDriveIn() {
        Call call = openGround(FAR);
        call.vehicle().summonDistance = 60;
        return call;
    }

    /**Runs the call until it's just checked the route ahead, then puts a pillar 3 blocks across on the route the distance ahead.**/
    private static void putPillarInTheWay(Call call, double ahead) {
        call.runTo(Phase.DRIVE);
        int rechecks = call.job.getRechecks();
        assertTrue("checked the route", call.runUntil(() -> call.job.getRechecks() > rechecks));
        Route route = call.job.getRoute();
        Point3D position = call.vehicle().getPosition();
        int nearest = 0;
        for (int i = 0; i < route.poses.size(); ++i) {
            Route.Pose pose = route.poses.get(i);
            if (Math.hypot(pose.x - position.x, pose.z - position.z) < Math.hypot(route.poses.get(nearest).x - position.x, route.poses.get(nearest).z - position.z)) {
                nearest = i;
            }
        }
        int index = nearest + (int) Math.round(ahead / 0.5);
        assertTrue("route long enough to put a pillar on", index < route.poses.size() - 20);
        Route.Pose pose = route.poses.get(index);
        int x = (int) Math.floor(pose.x);
        int z = (int) Math.floor(pose.z);
        call.world.terrain.fill(x - 1, pose.y, z - 1, x + 1, pose.y + 1, z + 1);
    }

    /**True if the vehicle fits where it is on the world as it is now.**/
    private static boolean fits(Call call) {
        FakeSummonVehicle vehicle = call.vehicle();
        if (vehicle == null) {
            //Mid-teleport.
            return true;
        }
        PoseChecker checker = new PoseChecker(new TerrainMap(call.world.terrain), vehicle.type.shape);
        return checker.canDrive(vehicle.getPosition().x, 0, vehicle.getPosition().z, vehicle.getYaw());
    }

    @Test
    public void routeIsRecheckedCheaply() {
        Call call = longDriveIn();
        call.runTo(Phase.DRIVE);
        int callsBefore = call.world.counter.getWorldCalls();
        call.finish();
        int checks = call.job.getRechecks();
        int calls = call.world.counter.getWorldCalls() - callsBefore;
        System.out.println(String.format("RECHECK %d checks over the drive asked the world %d times, %.0f a check", checks, calls, (double) calls / checks));
        assertTrue("checked", checks > 2);
        assertEquals("found blocks in the way", 0, call.job.getRechecksBlocked());
        assertTrue(calls + " world calls for " + checks + " checks", calls <= checks * 400);
        assertLastMessage(call, LanguageSystem.INTERACT_PHONE_ARRIVED);
        call.checkSafe();
    }

    @Test
    public void blockPutOnTheRouteFarAheadIsDrivenRound() {
        Call call = longDriveIn();
        putPillarInTheWay(call, 30);
        boolean[] fitted = { true };
        double[] slowest = { Double.MAX_VALUE };
        call.runUntil(() -> {
            fitted[0] &= fits(call);
            if (call.vehicle() != null && call.distanceToPlayer() > ARRIVED_DISTANCE + 4) {
                slowest[0] = Math.min(slowest[0], call.vehicle().getSpeed());
            }
            return false;
        });
        assertTrue("finished", call.done);
        assertTrue("noticed", call.job.getRechecksBlocked() > 0);
        assertTrue("drove through it", fitted[0]);
        assertFalse("stopped to plan again", call.phasesSeen.contains(Phase.REPLAN));
        assertTrue("slowed to " + slowest[0] + " on the way", slowest[0] > 0.5);
        assertEquals("teleports", 1, call.world.teleports);
        assertLastMessage(call, LanguageSystem.INTERACT_PHONE_ARRIVED);
        assertTrue("near the player, " + call.distanceToPlayer(), call.distanceToPlayer() < ARRIVED_DISTANCE);
        call.checkSafe();
    }

    @Test
    public void blockPutOnTheRouteNearAheadIsStoppedFor() {
        //Too near to plan a way round as it drives on: it stops short, then plans again from there.
        Call call = longDriveIn();
        putPillarInTheWay(call, 18);
        boolean[] fitted = { true };
        call.runUntil(() -> {
            fitted[0] &= fits(call);
            return false;
        });
        assertTrue("finished", call.done);
        assertTrue("noticed", call.job.getRechecksBlocked() > 0);
        assertTrue("drove through it", fitted[0]);
        assertTrue("replanned", call.phasesSeen.contains(Phase.REPLAN));
        assertLastMessage(call, LanguageSystem.INTERACT_PHONE_ARRIVED);
        call.checkSafe();
    }

    //-----WEAK BRAKES-----

    /**Calls a car with weak brakes from afar on open ground, and returns how far from the end of its route it came to rest.**/
    private static double callWeakBrakedCar() {
        SummonScenarios.Vehicle car = car();
        SummonScenarios.Vehicle weak = new SummonScenarios.Vehicle("weakbrakes", 4.2, 1.9, 1.5, 0, 2.6, car.dynamics.copy().brakes(1.5));
        FakeSummonWorld world = new FakeSummonWorld(FakeTerrain.flat(150));
        FakeSummonPlayer player = world.addPlayer(0.5, 0, 0.5);
        FakeSummonVehicle vehicle = world.addVehicle(weak, FAR + 0.5, 0.5, 0);
        Call call = new Call(world, player, vehicle);
        call.finish();
        assertLastMessage(call, LanguageSystem.INTERACT_PHONE_ARRIVED);
        call.checkSafe();
        Route.Pose end = call.job.getRoute().getEnd();
        return Math.hypot(call.vehicle().getPosition().x - end.x, call.vehicle().getPosition().z - end.z);
    }

    @Test
    public void weakBrakesStopInTheRightPlaceTheSecondTime() {
        //The first time it finds out its brakes are weak as it stops, too late.  The next call of the same kind of
        //vehicle plans to brake as gently as they can.
        double first = callWeakBrakedCar();
        double second = callWeakBrakedCar();
        assertTrue("first stopped " + first + " off", first > 1);
        assertTrue("second stopped " + second + " off", second < 0.3);
    }

    //-----FOLLOWING THE CALLER-----

    /**Runs a call until the vehicle's been driving in a few ticks.**/
    private static void startDriving(Call call) {
        call.runTo(Phase.DRIVE);
        for (int i = 0; i < 10; ++i) {
            call.tick();
        }
    }

    @Test
    public void callerSteppingAShortWayIsNotFollowed() {
        Call call = openGround(FAR);
        startDriving(call);
        call.player.position.set(2.5, 0, 0.5);
        call.finish();
        assertEquals("plans to follow", 0, call.job.getFollows());
        assertLastMessage(call, LanguageSystem.INTERACT_PHONE_ARRIVED);
        assertTrue("near the player, " + call.distanceToPlayer(), call.distanceToPlayer() < ARRIVED_DISTANCE);
        call.checkSafe();
    }

    @Test
    public void callerWalkingOffIsFollowedWithoutStopping() {
        Call call = openGround(FAR);
        startDriving(call);
        //They walk 15 blocks off to the side.
        for (int i = 1; i <= 3; ++i) {
            call.player.position.set(0.5 + 5 * i, 0, 0.5);
            call.tick();
        }
        //It plans the way to them as it drives on, and never stops until it pulls up by them.
        double[] slowest = { Double.MAX_VALUE };
        call.runUntil(() -> {
            if (call.distanceToPlayer() > ARRIVED_DISTANCE + 4) {
                slowest[0] = Math.min(slowest[0], call.vehicle().getSpeed());
            }
            return false;
        });
        assertTrue("finished", call.done);
        assertTrue("followed", call.job.getFollows() >= 1);
        assertFalse("stopped to plan again", call.phasesSeen.contains(Phase.REPLAN));
        assertTrue("slowed to " + slowest[0] + " on the way", slowest[0] > 0.5);
        assertEquals("teleports", 1, call.world.teleports);
        assertLastMessage(call, LanguageSystem.INTERACT_PHONE_ARRIVED);
        assertTrue("near the player, " + call.distanceToPlayer(), call.distanceToPlayer() < ARRIVED_DISTANCE);
        assertTrue("on the player", nearestToPlayer(call) > PLAYER_RADIUS);
        call.checkSafe();
    }

    @Test
    public void callerWhoKeepsMovingIsFollowedOnlySoOften() {
        Call call = openGround(FAR);
        startDriving(call);
        //They keep running round in a circle, 12 blocks across, a lap every 6 seconds.
        long[] lastStart = { -1 };
        int[] starts = { 0 };
        int[] tick = { 0 };
        call.runUntil(() -> {
            double angle = 2 * Math.PI * ++tick[0] / 120;
            call.player.position.set(0.5 + 6 * Math.sin(angle), 0, 0.5 + 6 * Math.cos(angle));
            if (call.job.getFollows() > starts[0]) {
                starts[0] = call.job.getFollows();
                assertTrue("plans " + (call.world.time - lastStart[0]) + " ticks apart", lastStart[0] < 0 || call.world.time - lastStart[0] >= 40);
                lastStart[0] = call.world.time;
            }
            return false;
        });
        assertTrue("finished", call.done);
        assertTrue("followed", call.job.getFollows() >= 1);
        assertTrue("planned " + call.job.getFollows() + " times", call.job.getFollows() <= VehicleSummonJob.MAX_FOLLOWS);
        assertEquals("teleports", 1, call.world.teleports);
        call.checkSafe();
    }

    @Test
    public void followingCallerStopsWithTheCall() {
        //Cut off while it's planning to follow them, it's parked as any other drive is.
        Call call = openGround(FAR);
        startDriving(call);
        call.player.position.set(15.5, 0, 0.5);
        assertTrue("planning to follow", call.runUntil(() -> call.job.isPlanningToFollow()));
        call.budget = 0;
        call.job.cancel();
        call.tick();
        assertTrue("finished", call.done);
        call.checkSafe();
    }

    //-----ON WATER-----

    /**Flat ground with the player in the middle, and a lake from x = 6 on, its top level with the ground.**/
    private static FakeTerrain lakeShore() {
        return FakeTerrain.flat(150).fillWater(6, -3, -150, 150, -1, 150);
    }

    /**An island 21 blocks across round the player, in a lake that reaches as far as the world.**/
    private static FakeTerrain island() {
        return FakeTerrain.flat(150).fillWater(-150, -3, -150, 150, -1, -11).fillWater(-150, -3, 11, 150, -1, 150).fillWater(-150, -3, -10, -11, -1, 10).fillWater(11, -3, -10, 150, -1, 10);
    }

    /**A call to the vehicle of the type the distance off along +X, on the terrain, with the player at the origin.**/
    private static Call call(FakeTerrain terrain, SummonScenarios.Vehicle type, double distance) {
        FakeSummonWorld world = new FakeSummonWorld(terrain);
        FakeSummonPlayer player = world.addPlayer(0.5, 0, 0.5);
        FakeSummonVehicle vehicle = world.addVehicle(type, distance + 0.5, 0.5, 0);
        return new Call(world, player, vehicle);
    }

    /**True if the vehicle's origin is over water.**/
    private static boolean isOnWater(Call call) {
        Point3D position = call.vehicle().getPosition();
        return new TerrainMap(call.world.terrain).isLiquid((int) Math.floor(position.x), -1, (int) Math.floor(position.z));
    }

    /**Runs the call to the end, checking whenever the vehicle's driving that it's on the water.**/
    private static void finishOnWater(Call call) {
        while (!call.done) {
            if (call.job.getPhase() == Phase.DRIVE) {
                assertTrue("on the water at " + call.vehicle().getPosition(), isOnWater(call));
            }
            call.tick();
        }
    }

    @Test
    public void farBoatComesToTheWatersEdgeNearestThePlayer() {
        Call call = call(lakeShore(), SummonScenarios.vehicle("boat"), FAR);
        finishOnWater(call);
        assertEquals("teleports", 1, call.world.teleports);
        assertTrue("drove", call.phasesSeen.contains(Phase.DRIVE));
        assertLastMessage(call, LanguageSystem.INTERACT_PHONE_ARRIVED);
        //Side on to the bank by where the player comes down to it, on the water.
        FakeSummonVehicle boat = call.vehicle();
        assertTrue("on the water", isOnWater(call));
        assertTrue("by the bank, " + boat.getPosition(), boat.getPosition().x < 10 && Math.abs(boat.getPosition().z - 0.5) < 4);
        double offAlongTheBank = Math.abs(RotationMatrix.clampAngle(boat.getYaw())) % 180;
        assertTrue("side on, facing " + boat.getYaw(), Math.min(offAlongTheBank, 180 - offAlongTheBank) < 15);
        call.checkSafe();
    }

    @Test
    public void nearbyBoatComesOverTheWaterWithoutTeleporting() {
        Call call = call(lakeShore(), SummonScenarios.vehicle("boat"), NEAR + 5);
        finishOnWater(call);
        assertEquals("teleports", 0, call.world.teleports);
        assertLastMessage(call, LanguageSystem.INTERACT_PHONE_ARRIVED);
        assertTrue("by the bank, " + call.vehicle().getPosition(), call.vehicle().getPosition().x < 10);
        call.checkSafe();
    }

    @Test
    public void boatWithNoWaterNearThePlayerStaysWhereItIs() {
        //From afar, and from a lake nearby that's further than the player can walk to its edge from where they stand.
        for (double distance : new double[] { FAR, 34 }) {
            FakeTerrain terrain = FakeTerrain.flat(150).fillWater(30, -3, -150, 150, -1, 150);
            Call call = call(terrain, SummonScenarios.vehicle("boat"), distance);
            Point3D before = call.vehicle().getPosition().copy();
            call.finish();
            assertEquals("teleports", 0, call.world.teleports);
            assertLastMessage(call, LanguageSystem.INTERACT_PHONE_NOWATER);
            assertTrue("moved", before.isDistanceToCloserThan(call.vehicle().getPosition(), 0.01));
            call.checkSafe();
        }
    }

    @Test
    public void amphibiousVehicleComesOverTheWaterAndAshoreBesideThePlayer() {
        Call call = call(island(), SummonScenarios.vehicle("amphib"), FAR);
        boolean wasOnWater = false;
        while (!call.done) {
            wasOnWater |= call.job.getPhase() == Phase.DRIVE && isOnWater(call);
            call.tick();
        }
        assertTrue("crossed the water", wasOnWater);
        assertLastMessage(call, LanguageSystem.INTERACT_PHONE_ARRIVED);
        assertFalse("ashore", isOnWater(call));
        assertTrue("near the player, " + call.distanceToPlayer(), call.distanceToPlayer() < ARRIVED_DISTANCE);
        call.checkSafe();
    }

    @Test
    public void cancellingABoatLeavesItParkedOnTheWater() {
        Call call = call(lakeShore(), SummonScenarios.vehicle("boat"), FAR);
        call.runTo(Phase.DRIVE);
        for (int i = 0; i < 20; ++i) {
            call.tick();
        }
        call.job.cancel();
        call.tick();
        assertTrue("on the water", isOnWater(call));
        call.checkSafe();
    }

    //-----FLYING-----

    /**
     * Flat open ground with the player in the middle, and an aircraft that flies in the distance away: placed in the
     * air if far, or flying over from where it is if near.  Under a roof if set.
     */
    private static Call aircraft(double distance, boolean roofed) {
        FakeTerrain terrain = FakeTerrain.flat(150);
        if (roofed) {
            terrain.fill((int) distance - 5, 5, -5, (int) distance + 5, 5, 5);
        }
        return aircraft(terrain, distance);
    }

    private static Call aircraft(FakeTerrain terrain, double distance) {
        FakeSummonWorld world = new FakeSummonWorld(terrain);
        FakeSummonPlayer player = world.addPlayer(0.5, 0, 0.5);
        FakeSummonVehicle vehicle = world.addVehicle(car(), distance + 0.5, 0.5, 0);
        vehicle.aircraft = true;
        vehicle.flyIn = true;
        return new Call(world, player, vehicle);
    }

    /**A tower two blocks across and the height tall, whose bottom corner is at the position, on flat open ground.**/
    private static FakeTerrain groundWithTower(int x, int z, int height) {
        return FakeTerrain.flat(150).fill(x, 0, z, x + 1, height - 1, z + 1);
    }

    /**Checks it's landed safe: there once, on the ground, flight handed back, gear down and parked, near the player but not on them.**/
    private static void checkLanded(Call call) {
        assertLastMessage(call, LanguageSystem.INTERACT_PHONE_LANDED);
        FakeSummonVehicle vehicle = call.vehicle();
        assertFalse("flown", vehicle.isFlown());
        assertFalse("held", vehicle.held);
        assertFalse("gear up", vehicle.gearUp);
        assertTrue("wheels down", vehicle.hasWheelsDown());
        assertEquals("on the ground", 0, vehicle.getHeight(), 0.2);
        assertTrue("near the player, " + call.distanceToPlayer(), call.distanceToPlayer() < 22);
        assertTrue("on the player", nearestToPlayer(call) > PLAYER_RADIUS);
        call.checkSafe();
    }

    /**Checks it's left held in the air: there once, flown where it is, with nothing held on.**/
    private static void checkHeldInAir(Call call) {
        checkHeldInAir(null, call);
    }

    private static void checkHeldInAir(Phase phase, Call call) {
        assertEquals("vehicles", 1, call.world.count(call.vehicleID));
        FakeSummonVehicle vehicle = call.vehicle();
        assertTrue(phase + ": held", vehicle.held);
        assertTrue("flown", vehicle.isFlown());
        assertFalse("still driven", vehicle.isMarkedDriving());
        assertEquals(0, vehicle.throttle, 0);
        Point3D position = vehicle.getPosition().copy();
        for (int i = 0; i < 100; ++i) {
            call.world.tick();
        }
        assertTrue("moved while held", position.isDistanceToCloserThan(vehicle.getPosition(), 0.01));
    }

    @Test
    public void farAircraftFliesInAndLands() {
        Call call = aircraft(FAR, false);
        call.finish();
        assertEquals("teleports", 1, call.world.teleports);
        assertTrue("flew", call.phasesSeen.containsAll(EnumSet.of(Phase.FLY_TO_PLAYER, Phase.FIND_LANDING, Phase.FLY_TO_LANDING, Phase.DESCEND)));
        assertFalse("climbed", call.phasesSeen.contains(Phase.CLIMB));
        assertEquals(LanguageSystem.INTERACT_PHONE_ONITSWAY.key, call.player.messages.get(0).key);
        checkLanded(call);
    }

    @Test
    public void nearbyAircraftClimbsFliesOverAndLands() {
        Call call = aircraft(NEAR, false);
        call.finish();
        assertEquals("teleports", 0, call.world.teleports);
        assertTrue("flew", call.phasesSeen.containsAll(EnumSet.of(Phase.CLIMB, Phase.FLY_TO_PLAYER, Phase.FIND_LANDING, Phase.FLY_TO_LANDING, Phase.DESCEND)));
        checkLanded(call);
    }

    @Test
    public void nearbyAircraftTowingLeavesTrailerParkedOnGround() {
        Call call = aircraft(NEAR, false);
        FakeSummonVehicle.FakeTrailer towed = call.vehicle().hitch(SummonScenarios.vehicle("cartrailer").trailer);
        double startX = towed.x;
        double startZ = towed.z;
        call.finish();
        assertEquals("teleports", 0, call.world.teleports);
        assertEquals("unhitched", 0, call.vehicle().getTowedCount());
        assertTrue("trailer parked", towed.parkingBrake);
        assertEquals("trailer stayed put", 0, Math.hypot(towed.x - startX, towed.z - startZ), 0.01);
        boolean toldLeft = false;
        for (LanguageSystem.LanguageEntry entry : call.player.messages) {
            if (entry.key.equals(LanguageSystem.INTERACT_PHONE_TRAILERSLEFT.key)) {
                toldLeft = true;
                break;
            }
        }
        assertTrue("told player trailer was left", toldLeft);
        checkLanded(call);
    }

    @Test
    public void farAircraftFliesOverTowerOnTheWayIn() {
        //Halfway between where it's placed, the summon distance in front of the player, and the player.
        Call call = aircraft(groundWithTower(0, 16, 30), FAR);
        call.finish();
        assertTrue("cruising at " + call.job.getCruiseY(), call.job.getCruiseY() + car().shape.bottom >= 30 + 10);
        assertEquals("teleports", 1, call.world.teleports);
        checkLanded(call);
    }

    @Test
    public void nearbyAircraftFliesOverTowerOnItsWayOver() {
        //Between where it is and the player, off to the side of them.
        Call call = aircraft(groundWithTower(6, -1, 25), NEAR);
        call.finish();
        assertTrue("cruising at " + call.job.getCruiseY(), call.job.getCruiseY() + car().shape.bottom >= 25 + 10);
        assertEquals("teleports", 0, call.world.teleports);
        checkLanded(call);
    }

    @Test
    public void flightPlanIsTheSameHoweverItsSliced() {
        double[] cruise = new double[2];
        int[] planTicks = new int[2];
        for (int i = 0; i < 2; ++i) {
            Call call = aircraft(groundWithTower(0, 16, 30).fill(-3, 0, 6, -2, 18, 7), FAR);
            //A microsecond a tick checks about a column a tick.
            call.budget = i == 0 ? BUDGET : 1000;
            int run = i;
            call.runUntil(() -> {
                if (call.job.getPhase() == Phase.PLAN_FLIGHT) {
                    ++planTicks[run];
                }
                return false;
            });
            assertTrue("finished", call.done);
            cruise[i] = call.job.getCruiseY();
            assertLastMessage(call, LanguageSystem.INTERACT_PHONE_LANDED);
        }
        assertEquals("cruise height", cruise[0], cruise[1], 0);
        assertTrue("planned over " + planTicks[1] + " ticks", planTicks[1] > 10 * planTicks[0]);
    }

    @Test
    public void flightAsksTheWorldLittle() {
        Call call = aircraft(groundWithTower(0, 16, 30), FAR);
        call.finish();
        int calls = call.world.counter.getWorldCalls();
        System.out.println("FLIGHT world calls " + calls + " (blocks " + call.world.counter.blocks + ", clear " + call.world.counter.clear + ")");
        //It was about 25,000 looking up blocks one by one round the player and where it was placed.
        assertTrue("world calls " + calls, calls < 3000);
    }

    @Test
    public void aircraftComesToPlayerUnderALoneBlock() {
        //Like a lamp hanging over them.
        Call call = aircraft(FakeTerrain.flat(150).fill(0, 4, 0, 0, 4, 0), FAR);
        call.finish();
        checkLanded(call);
    }

    @Test
    public void aircraftWontComeToPlayerUnderARoof() {
        for (int[] roof : new int[][] { { -1, -1, 1, 1 }, { 1, -3, 4, 3 }, { -1, 0, 0, 0 } }) {
            //Over them, off to one side of them but still over their edge, and just two blocks.
            Call call = aircraft(FakeTerrain.flat(150).fill(roof[0], 6, roof[1], roof[2], 6, roof[3]), FAR);
            call.finish();
            assertLastMessage(call, LanguageSystem.INTERACT_PHONE_INDOORS);
            assertEquals("teleports", 0, call.world.teleports);
            call.checkSafe();
        }
    }

    @Test
    public void aircraftLandsOnADeckOfSlabs() {
        //The player on a deck of bottom slabs at y = 0, 30 blocks across, with nothing under it for 8 blocks.
        FakeTerrain terrain = new FakeTerrain().fill(-150, -9, -150, 150, -9, 150).fillPartial(-15, 0, -15, 15, 0, 15, 8);
        FakeSummonWorld world = new FakeSummonWorld(terrain);
        FakeSummonPlayer player = world.addPlayer(0.5, 0.5, 0.5);
        FakeSummonVehicle vehicle = world.addVehicle(car(), FAR + 0.5, 0.5, 0);
        vehicle.aircraft = true;
        vehicle.flyIn = true;
        Call call = new Call(world, player, vehicle);
        call.finish();
        assertLastMessage(call, LanguageSystem.INTERACT_PHONE_LANDED);
        FakeSummonVehicle landed = call.vehicle();
        assertFalse("flown", landed.isFlown());
        assertFalse("held", landed.held);
        //Resting on the slabs' tops, half a block up, on the deck by the player.
        assertEquals("on the deck", 0.5, landed.getHeight(), 0.2);
        assertTrue("near the player, " + call.distanceToPlayer(), call.distanceToPlayer() < 15);
        assertTrue("on the player", nearestToPlayer(call) > PLAYER_RADIUS);
        call.checkSafe();
    }

    @Test
    public void aircraftWithNowhereToLandHovers() {
        //Water everywhere it could land.
        FakeTerrain terrain = FakeTerrain.flat(150);
        for (int x = -25; x <= 25; ++x) {
            for (int z = -25; z <= 25; ++z) {
                terrain.addLiquid(x, 0, z);
            }
        }
        Call call = aircraft(terrain, FAR);
        call.finish();
        assertLastMessage(call, LanguageSystem.INTERACT_PHONE_HOVERING);
        assertTrue("well above the ground", call.vehicle().getHeight() > 5);
        checkHeldInAir(call);
    }

    @Test
    public void nearbyAircraftUnderARoofDoesntTakeOff() {
        Call call = aircraft(NEAR, true);
        call.finish();
        assertFalse("climbed", call.phasesSeen.contains(Phase.CLIMB));
        assertEquals("teleports", 0, call.world.teleports);
        assertLastMessage(call, LanguageSystem.INTERACT_PHONE_NOROOMABOVE);
        assertFalse("flown", call.vehicle().isFlown());
        call.checkSafe();
    }

    /**Runs ticks until the call's finished, and returns how many it took.**/
    private static int ticksToFinish(Call call) {
        int[] ticks = { 0 };
        call.runUntil(() -> {
            ++ticks[0];
            return false;
        });
        assertTrue("finished in time", call.done);
        return ticks[0];
    }

    @Test
    public void blockedFlightClimbsOverAndCarriesOn() {
        //Something's put up across the way in, at the height it's flying, after it's worked out how high to fly.
        Call call = aircraft(FAR, false);
        call.runTo(Phase.FLY_TO_PLAYER);
        call.tick();
        FakeSummonVehicle vehicle = call.vehicle();
        int bottom = (int) Math.floor(vehicle.getPosition().y + car().shape.bottom);
        int top = (int) Math.floor(vehicle.getPosition().y + car().shape.top);
        call.world.terrain.fill(-15, bottom - 1, 15, 15, top + 1, 16);
        int ticks = ticksToFinish(call);
        assertTrue("climbed", call.phasesSeen.contains(Phase.CLIMB));
        assertTrue("took " + ticks + " ticks", ticks < 20 * 45);
        assertEquals("teleports", 1, call.world.teleports);
        checkLanded(call);
    }

    @Test
    public void farAircraftThatCantGetThroughIsPutOnTheGround() {
        Call call = aircraft(FAR, false);
        call.runTo(Phase.FLY_TO_PLAYER);
        call.vehicle().jammed = true;
        int ticks = ticksToFinish(call);
        //Well before its flight would've run out of time.
        assertTrue("took " + ticks + " ticks", ticks < 20 * 20);
        assertEquals("teleports", 2, call.world.teleports);
        assertLastMessage(call, LanguageSystem.INTERACT_PHONE_BROUGHT);
        FakeSummonVehicle vehicle = call.vehicle();
        vehicle.jammed = false;
        assertFalse("flown", vehicle.isFlown());
        assertFalse("gear up", vehicle.gearUp);
        assertTrue("near the player, " + call.distanceToPlayer(), call.distanceToPlayer() < ARRIVED_DISTANCE + PLACEMENT_EXTRA);
        call.checkSafe();
    }

    @Test
    public void nearbyAircraftThatCantGetThroughIsntTeleported() {
        Call call = aircraft(NEAR, false);
        call.runTo(Phase.CLIMB);
        assertTrue("got off the ground", call.runUntil(() -> call.vehicle().getHeight() > 3));
        call.vehicle().jammed = true;
        int ticks = ticksToFinish(call);
        assertTrue("took " + ticks + " ticks", ticks < 20 * 20);
        assertFalse("looked for somewhere to put it", call.phasesSeen.contains(Phase.FIND_SPOT));
        assertEquals("teleports", 0, call.world.teleports);
        assertLastMessage(call, LanguageSystem.INTERACT_PHONE_FLIGHTSTOPPED);
        call.vehicle().jammed = false;
        checkHeldInAir(call);
    }

    @Test
    public void playerGettingInMidFlightTakesOver() {
        Call call = aircraft(FAR, false);
        call.runTo(Phase.FLY_TO_PLAYER);
        call.tick();
        int messages = call.player.messages.size();
        call.vehicle().riderID = call.player.id;
        call.tick();
        assertTrue("finished", call.done);
        assertEquals("told them anything", messages, call.player.messages.size());
        FakeSummonVehicle vehicle = call.vehicle();
        assertFalse("flown", vehicle.isFlown());
        assertFalse("held", vehicle.held);
        assertFalse("still driven", vehicle.isMarkedDriving());
        assertEquals("vehicles", 1, call.world.count(call.vehicleID));
    }

    /**Runs a flight until it starts coming down, then moves the player under it.  Returns where they were.**/
    private static Point3D stepUnderLandingAircraft(Call call) {
        call.runTo(Phase.DESCEND);
        Point3D from = call.player.position.copy();
        Point3D position = call.vehicle().getPosition();
        call.player.position.set(position.x + 0.4, 0, position.z - 0.3);
        return from;
    }

    @Test
    public void aircraftWaitsAbovePlayerUnderWhereItsLanding() {
        Call call = aircraft(FAR, false);
        Point3D from = stepUnderLandingAircraft(call);
        double lowest = Double.MAX_VALUE;
        for (int i = 0; i < 20 * 15; ++i) {
            call.tick();
            assertFalse("finished while they were under it", call.done);
            lowest = Math.min(lowest, call.vehicle().getHeight());
        }
        assertTrue("came down to " + lowest + " over them", lowest > 1.8 + 1);
        assertEquals("waiting", Phase.DESCEND, call.job.getPhase());
        //They step out from under it.  It carries on down.
        call.player.position.set(from.x, from.y, from.z);
        call.finish();
        assertEquals("teleports", 1, call.world.teleports);
        checkLanded(call);
    }

    @Test
    public void aircraftNeverLandsOnPlayerWhoStaysUnderIt() {
        Call call = aircraft(FAR, false);
        stepUnderLandingAircraft(call);
        double[] lowest = { Double.MAX_VALUE };
        call.runUntil(() -> {
            if (call.job.getPhase() == Phase.DESCEND) {
                lowest[0] = Math.min(lowest[0], call.vehicle().getHeight());
            }
            return false;
        });
        assertTrue("finished", call.done);
        assertTrue("came down to " + lowest[0] + " over them", lowest[0] > 1.8 + 1);
        //Its flight ran out of time, so it's put on the ground by them instead.
        assertLastMessage(call, LanguageSystem.INTERACT_PHONE_BROUGHT);
        assertTrue("on the player", nearestToPlayer(call) > PLAYER_RADIUS);
        call.checkSafe();
    }

    @Test
    public void aircraftWaitsAboveObstacleUnderWhereItsLanding() {
        Call call = aircraft(FAR, false);
        call.runTo(Phase.DESCEND);
        Point3D under = call.vehicle().getPosition().copy();
        double[] obstacle = { under.x - 0.5, 0, under.z - 0.5, under.x + 0.5, 2.0, under.z + 0.5 };
        call.world.things.add(obstacle);
        double lowest = Double.MAX_VALUE;
        for (int i = 0; i < 20 * 15; ++i) {
            call.tick();
            assertFalse("finished while obstacle was under it", call.done);
            lowest = Math.min(lowest, call.vehicle().getHeight());
        }
        assertTrue("came down to " + lowest + " over obstacle", lowest > 2.0 + 1);
        assertEquals("waiting", Phase.DESCEND, call.job.getPhase());
        //Obstacle moves away.  It carries on down.
        call.world.things.clear();
        call.finish();
        assertEquals("teleports", 1, call.world.teleports);
        checkLanded(call);
    }

    private static final Phase[] FLIGHT_PHASES = { Phase.TELEPORT_SPAWN, Phase.CLIMB, Phase.FLY_TO_PLAYER, Phase.FIND_LANDING, Phase.FLY_TO_LANDING, Phase.DESCEND };

    /**Sets up a flight and runs it to the phase, ready to be cut off there: nearby if it's climbing, else from afar.**/
    private static Call flightAt(Phase phase) {
        Call call = aircraft(phase == Phase.CLIMB ? NEAR : FAR, false);
        call.runTo(phase);
        if (phase == Phase.CLIMB || phase == Phase.DESCEND) {
            //Off the ground, so there's something to hold up.
            call.runUntil(() -> call.vehicle().getHeight() > 1);
        }
        return call;
    }

    @Test
    public void cancelWhileFlyingHoldsItInTheAir() {
        for (Phase phase : FLIGHT_PHASES) {
            Call call = flightAt(phase);
            call.job.cancel();
            call.tick();
            assertTrue(phase + ": finished", call.done);
            checkHeldInAir(phase, call);
        }
    }

    @Test
    public void playerLeavingWhileFlyingHoldsItInTheAir() {
        for (Phase phase : FLIGHT_PHASES) {
            Call call = flightAt(phase);
            call.world.players.clear();
            call.tick();
            assertTrue(phase + ": finished", call.done);
            checkHeldInAir(phase, call);
        }
    }

    @Test
    public void failingWhileFlyingHoldsItInTheAirAndSaysSo() {
        for (Phase phase : FLIGHT_PHASES) {
            Call call = flightAt(phase);
            call.job.fail();
            assertLastMessage(call, LanguageSystem.INTERACT_PHONE_FAILED);
            call.tick();
            assertTrue(phase + ": finished", call.done);
            checkHeldInAir(phase, call);
        }
    }

    //-----CUT OFF-----

    /**Sets up a call and runs it to the phase, ready to be cut off there.**/
    private static Call callAt(Phase phase) {
        Call call;
        switch (phase) {
            case LOCATE: {
                FakeSummonWorld world = new FakeSummonWorld(FakeTerrain.flat(150));
                FakeSummonPlayer player = world.addPlayer(0.5, 0, 0.5);
                call = new Call(world, player, world.addUnloadedVehicle(car(), FAR + 0.5, 0.5, 0));
                call.tick();
                break;
            }
            case REPLAN: {
                call = openGround(FAR);
                jamWhileDriving(call);
                break;
            }
            case FIND_SPOT: {
                call = narrowPassage();
                break;
            }
            default: {
                call = openGround(FAR);
                break;
            }
        }
        call.runTo(phase);
        return call;
    }

    private static final Phase[] GROUND_PHASES = { Phase.LOCATE, Phase.PLAN_GROUND, Phase.TELEPORT_SPAWN, Phase.DRIVE, Phase.REPLAN, Phase.FIND_SPOT };

    @Test
    public void cancelInEveryPhaseLeavesItParked() {
        for (Phase phase : GROUND_PHASES) {
            Call call = callAt(phase);
            call.job.cancel();
            call.tick();
            assertTrue(phase + ": finished", call.done);
            call.vehicle().jammed = false;
            call.checkSafe();
        }
    }

    @Test
    public void playerLeavingInEveryPhaseLeavesItParked() {
        for (Phase phase : GROUND_PHASES) {
            Call call = callAt(phase);
            call.world.players.clear();
            call.tick();
            assertTrue(phase + ": finished", call.done);
            call.vehicle().jammed = false;
            call.checkSafe();
        }
    }

    @Test
    public void failingInEveryPhaseLeavesItParkedAndSaysSo() {
        for (Phase phase : GROUND_PHASES) {
            Call call = callAt(phase);
            call.job.fail();
            assertLastMessage(call, LanguageSystem.INTERACT_PHONE_FAILED);
            call.tick();
            assertTrue(phase + ": finished", call.done);
            call.vehicle().jammed = false;
            call.checkSafe();
        }
    }

    @Test
    public void vehicleGoingMidDriveLosesContact() {
        Call call = openGround(FAR);
        call.runTo(Phase.DRIVE);
        call.vehicle().valid = false;
        call.tick();
        assertTrue("finished", call.done);
        assertLastMessage(call, LanguageSystem.INTERACT_PHONE_LOSTCONTACT);
    }

    //-----SOMEONE GETS IN-----

    @Test
    public void callerGettingInTakesOver() {
        Call call = openGround(FAR);
        call.runTo(Phase.DRIVE);
        int messages = call.player.messages.size();
        call.vehicle().riderID = call.player.id;
        call.tick();
        assertTrue("finished", call.done);
        assertEquals("told them anything", messages, call.player.messages.size());
        FakeSummonVehicle vehicle = call.vehicle();
        assertFalse("still driven", vehicle.isMarkedDriving());
        assertEquals(0, vehicle.throttle, 0);
        assertEquals(0, vehicle.rudder, 0);
    }

    @Test
    public void someoneElseGettingInWhilePlanningStopsTheTeleport() {
        Call call = openGround(FAR);
        call.runTo(Phase.PLAN_GROUND);
        call.vehicle().riderID = UUID.randomUUID();
        call.finish();
        assertEquals("teleports", 0, call.world.teleports);
        assertLastMessage(call, LanguageSystem.INTERACT_PHONE_INUSE);
        assertFalse("still driven", call.vehicle().isMarkedDriving());
    }

    //-----READY TO COME-----

    @Test
    public void vehicleThatCantComeSaysWhy() {
        checkRefused(vehicle -> vehicle.wrecked = true, LanguageSystem.INTERACT_PHONE_WRECKED);
        checkRefused(vehicle -> vehicle.hasEngine = false, LanguageSystem.INTERACT_PHONE_NOENGINE);
        checkRefused(vehicle -> vehicle.outOfFuel = true, LanguageSystem.INTERACT_PHONE_NOFUEL);
        checkRefused(vehicle -> vehicle.keyID = UUID.randomUUID(), LanguageSystem.INTERACT_PHONE_NEEDKEYCALL);
        checkRefused(vehicle -> vehicle.riderID = UUID.randomUUID(), LanguageSystem.INTERACT_PHONE_INUSE);
    }

    private static void checkRefused(Consumer<FakeSummonVehicle> setUp, LanguageEntry expected) {
        Call call = openGround(FAR);
        setUp.accept(call.vehicle());
        call.finish();
        assertLastMessage(call, expected);
        assertEquals("teleports", 0, call.world.teleports);
        assertEquals("vehicles", 1, call.world.count(call.vehicleID));
    }

    @Test
    public void callerWithTheKeyCanCall() {
        Call call = openGround(NEAR);
        UUID key = UUID.randomUUID();
        call.vehicle().keyID = key;
        call.player.keys.add(key);
        call.finish();
        assertLastMessage(call, LanguageSystem.INTERACT_PHONE_ARRIVED);
    }

    @Test
    public void vehicleLeftDrivenByAnEarlierCallIsParkedFirst() {
        Call call = openGround(NEAR);
        FakeSummonVehicle vehicle = call.vehicle();
        vehicle.beginDriving();
        vehicle.setParkingBrake(false);
        vehicle.setThrottle(1);
        call.tick();
        assertEquals(Phase.PLAN_GROUND, call.job.getPhase());
        assertFalse("still driven", vehicle.isMarkedDriving());
        assertEquals(0, vehicle.throttle, 0);
        assertTrue("parking brake", vehicle.hasParkingBrake());
    }
    //-----SERVER LIMITS-----

    @Test
    public void vehicleBeyondTheCallLimitIsRefused() {
        Call call = openGround(FAR);
        call.world.maxCallDistance = FAR / 2;
        call.finish();
        assertLastMessage(call, LanguageSystem.INTERACT_PHONE_TOOFAR);
        assertEquals("teleports", 0, call.world.teleports);
        assertEquals("vehicles", 1, call.world.count(call.vehicleID));
    }

    @Test
    public void unloadedVehicleBeyondTheCallLimitIsRefusedWithoutLoadingIt() {
        FakeSummonWorld world = new FakeSummonWorld(FakeTerrain.flat(150));
        world.maxCallDistance = FAR / 2;
        FakeSummonPlayer player = world.addPlayer(0.5, 0, 0.5);
        FakeSummonVehicle vehicle = world.addUnloadedVehicle(car(), FAR + 0.5, 0.5, 0);
        Call call = new Call(world, player, vehicle);
        call.finish();
        assertEquals("messages", 1, player.messages.size());
        assertLastMessage(call, LanguageSystem.INTERACT_PHONE_TOOFAR);
        assertNull("loaded it", world.getLoadedVehicle(vehicle.phoneID));
    }

    @Test
    public void vehicleWithinTheCallLimitComes() {
        Call call = openGround(FAR);
        call.world.maxCallDistance = FAR * 2;
        call.finish();
        assertLastMessage(call, LanguageSystem.INTERACT_PHONE_ARRIVED);
    }
    //-----IN ANOTHER DIMENSION-----

    /**A call to a vehicle that isn't in the player's world, and that the world knows nothing of.**/
    private static Call goneFromThisWorld() {
        Call call = openGround(FAR);
        call.vehicle().valid = false;
        call.world.forgetPosition(call.vehicleID);
        return call;
    }

    @Test
    public void vehicleNowhereIsNotFound() {
        Call call = goneFromThisWorld();
        call.finish();
        assertLastMessage(call, LanguageSystem.INTERACT_PHONE_NOTFOUND);
    }

    @Test
    public void vehicleInAnotherDimensionSaysSo() {
        Call call = goneFromThisWorld();
        call.world.inOtherWorld.add(call.vehicleID);
        call.finish();
        assertEquals("messages", 1, call.player.messages.size());
        assertLastMessage(call, LanguageSystem.INTERACT_PHONE_OTHERDIMENSION);
    }

    @Test
    public void vehicleLastSeenHereButNowInAnotherDimensionSaysSo() {
        FakeSummonWorld world = new FakeSummonWorld(FakeTerrain.flat(150));
        FakeSummonPlayer player = world.addPlayer(0.5, 0, 0.5);
        FakeSummonVehicle vehicle = world.addUnloadedVehicle(car(), FAR + 0.5, 0.5, 0);
        vehicle.valid = false;
        world.inOtherWorld.add(vehicle.phoneID);
        Call call = new Call(world, player, vehicle);
        call.finish();
        assertEquals(LanguageSystem.INTERACT_PHONE_CALLING.key, player.messages.get(0).key);
        assertLastMessage(call, LanguageSystem.INTERACT_PHONE_OTHERDIMENSION);
        assertNull("still looked for here", world.getLastPosition(vehicle.phoneID));
    }

    //-----TOWING-----

    /**The car towing a trailer, the distance away from the player on flat open ground.**/
    private static Call towing(double distance) {
        return towing(new FakeSummonWorld(FakeTerrain.flat(150)), distance);
    }

    private static Call towing(FakeSummonWorld world, double distance) {
        FakeSummonPlayer player = world.addPlayer(0.5, 0, 0.5);
        SummonScenarios.Vehicle type = SummonScenarios.vehicle("cartrailer");
        FakeSummonVehicle vehicle = world.addVehicle(type, distance + 0.5, 0.5, 0);
        vehicle.hitch(type.trailer);
        return new Call(world, player, vehicle);
    }

    private static boolean wasTold(Call call, LanguageEntry expected) {
        for (LanguageEntry message : call.player.messages) {
            if (message.key.equals(expected.key)) {
                return true;
            }
        }
        return false;
    }

    /**Checks the trailer is hitched to the vehicle again.**/
    private static void checkHitched(Call call) {
        FakeSummonVehicle vehicle = call.vehicle();
        assertEquals("trailers", 1, call.world.countTrailers());
        assertTrue("hitched", vehicle.hitched);
        assertEquals("towed", 1, vehicle.getTowedCount());
    }

    /**Checks the trailer is hitched to the vehicle again, lined up behind it, as it is after driving straight in.**/
    private static void checkHitchedBehind(Call call) {
        checkHitched(call);
        FakeSummonVehicle vehicle = call.vehicle();
        FakeSummonVehicle.FakeTrailer trailer = call.world.getTrailer();
        double[] behind = trailer.geometry.getLinedUp(vehicle.getPosition().x, vehicle.getPosition().z, vehicle.getYaw());
        assertTrue("trailer behind the vehicle", Math.hypot(trailer.x - behind[0], trailer.z - behind[1]) < 1);
    }

    /**Checks the trailer was left where it was, unhitched and parked.**/
    private static void checkTrailerLeft(Call call, double x, double z) {
        assertEquals("trailers", 1, call.world.countTrailers());
        FakeSummonVehicle.FakeTrailer trailer = call.world.getTrailer();
        assertEquals("trailer moved", 0, Math.hypot(trailer.x - x, trailer.z - z), 1E-9);
        assertTrue("trailer's parking brake", trailer.parkingBrake);
        assertEquals("towed", 0, call.vehicle().getTowedCount());
    }

    @Test
    public void farVehicleBringsItsTrailer() {
        Call call = towing(FAR);
        call.finish();
        assertEquals("teleported together", 1, call.world.trailerTeleports);
        assertTrue("waited to hitch", call.phasesSeen.contains(Phase.HITCH));
        assertTrue("drove", call.phasesSeen.contains(Phase.DRIVE));
        assertLastMessage(call, LanguageSystem.INTERACT_PHONE_ARRIVED);
        assertTrue("near the player, " + call.distanceToPlayer(), call.distanceToPlayer() < ARRIVED_DISTANCE);
        call.checkSafe();
        checkHitchedBehind(call);
        FakeSummonVehicle.FakeTrailer trailer = call.world.getTrailer();
        assertTrue("trailer clear of the player", Math.hypot(trailer.x - call.player.position.x, trailer.z - call.player.position.z) > 2);
    }

    @Test
    public void nearbyVehicleDrivesOverWithItsTrailer() {
        Call call = towing(NEAR);
        call.finish();
        assertEquals("teleports", 0, call.world.teleports);
        assertLastMessage(call, LanguageSystem.INTERACT_PHONE_ARRIVED);
        call.checkSafe();
        //Planned as before, without the trailer, it may not have it lined up behind yet.
        checkHitched(call);
    }

    @Test
    public void trailerThatCantComeTooIsTeleportedWithIt() {
        //A yard walled all round, as for the car alone, but roomier, for the car and its trailer to pull up in.
        FakeTerrain terrain = FakeTerrain.flat(150);
        int size = 18;
        terrain.fill(-size, 0, -size, size, 3, -size).fill(-size, 0, size, size, 3, size).fill(-size, 0, -size, -size, 3, size).fill(size, 0, -size, size, 3, size);
        Call call = towing(new FakeSummonWorld(terrain), FAR);
        call.finish();
        assertFalse("drove", call.phasesSeen.contains(Phase.DRIVE));
        assertEquals("teleported together", 1, call.world.trailerTeleports);
        assertLastMessage(call, LanguageSystem.INTERACT_PHONE_NOWAYTELEPORT);
        assertTrue("near the player, " + call.distanceToPlayer(), call.distanceToPlayer() < ARRIVED_DISTANCE);
        call.checkSafe();
        checkHitchedBehind(call);
        FakeSummonVehicle.FakeTrailer trailer = call.world.getTrailer();
        assertTrue("trailer in the yard", Math.abs(trailer.x) < size && Math.abs(trailer.z) < size);
    }

    @Test
    public void noRoomForTheTrailerLeavesItWhereItWas() {
        //A room round the player with room for the car but not the car and its trailer, in solid ground for a long way.
        FakeTerrain terrain = FakeTerrain.flat(150);
        int room = 3;
        int solid = 60;
        terrain.fill(-solid, 0, -solid, solid, 3, -room - 1).fill(-solid, 0, room + 1, solid, 3, solid).fill(-solid, 0, -room, -room - 1, 3, room).fill(room + 1, 0, -room, solid, 3, room);
        Call call = towing(new FakeSummonWorld(terrain), FAR);
        FakeSummonVehicle.FakeTrailer trailer = call.world.getTrailer();
        double x = trailer.x;
        double z = trailer.z;
        call.finish();
        assertTrue("told the trailer was left", wasTold(call, LanguageSystem.INTERACT_PHONE_TRAILERLEFT));
        assertEquals("teleported together", 0, call.world.trailerTeleports);
        assertEquals("teleports", 1, call.world.teleports);
        assertTrue("near the player, " + call.distanceToPlayer(), call.distanceToPlayer() < ARRIVED_DISTANCE);
        call.checkSafe();
        checkTrailerLeft(call, x, z);
    }

    @Test
    public void trailerThatDoesntHitchAgainIsLeftWhereItWasPut() {
        Call call = towing(FAR);
        call.world.hitchFails = true;
        call.finish();
        assertTrue("told it couldn't hitch", wasTold(call, LanguageSystem.INTERACT_PHONE_TRAILERUNHITCHED));
        assertLastMessage(call, LanguageSystem.INTERACT_PHONE_ARRIVED);
        call.checkSafe();
        FakeSummonVehicle.FakeTrailer trailer = call.world.getTrailer();
        assertTrue("trailer's parking brake", trailer.parkingBrake);
        assertTrue("trailer left out of sight, " + trailer.x + ", " + trailer.z, Math.hypot(trailer.x, trailer.z) > 15);
    }

    @Test
    public void vehicleTowingAChainLeavesItWhereItWas() {
        Call call = towing(FAR);
        call.vehicle().moreTowed = 1;
        FakeSummonVehicle.FakeTrailer trailer = call.world.getTrailer();
        double x = trailer.x;
        double z = trailer.z;
        call.finish();
        assertTrue("told what it towed was left", wasTold(call, LanguageSystem.INTERACT_PHONE_TRAILERSLEFT));
        assertLastMessage(call, LanguageSystem.INTERACT_PHONE_ARRIVED);
        assertEquals("teleported together", 0, call.world.trailerTeleports);
        call.checkSafe();
        checkTrailerLeft(call, x, z);
    }

    @Test
    public void vehicleBeingTowedIsRefused() {
        Call call = openGround(FAR);
        call.vehicle().towed = true;
        call.finish();
        assertLastMessage(call, LanguageSystem.INTERACT_PHONE_TOWED);
        assertEquals("teleports", 0, call.world.teleports);
        assertTrue("parked", call.vehicle().isParked());
    }

    @Test
    public void someoneInTheTrailerIsntTowedOff() {
        Call call = towing(FAR);
        call.world.getTrailer().riderID = UUID.randomUUID();
        call.finish();
        assertLastMessage(call, LanguageSystem.INTERACT_PHONE_INUSE);
        assertEquals("teleports", 0, call.world.teleports);
    }

    @Test
    public void someoneGettingIntoTheTrailerStopsIt() {
        Call call = towing(FAR);
        call.runTo(Phase.DRIVE);
        for (int i = 0; i < 20; ++i) {
            call.tick();
        }
        call.world.getTrailer().riderID = UUID.randomUUID();
        call.tick();
        assertTrue("finished", call.done);
        assertLastMessage(call, LanguageSystem.INTERACT_PHONE_INUSE);
        call.checkSafe();
        checkHitched(call);
    }

    /**Ways a call can be cut off: cancelled, the player gone, or failed.**/
    private static final String[] CUT_OFFS = { "cancel", "logout", "fail" };

    @Test
    public void cutOffWhileBringingATrailerLeavesBothParked() {
        for (Phase phase : new Phase[] { Phase.TELEPORT_SPAWN, Phase.HITCH, Phase.DRIVE }) {
            for (String cutOff : CUT_OFFS) {
                Call call = towing(FAR);
                call.runTo(phase);
                if (cutOff.equals("cancel")) {
                    call.job.cancel();
                } else if (cutOff.equals("logout")) {
                    call.world.players.clear();
                } else {
                    call.job.fail();
                }
                call.tick();
                assertTrue(phase + " " + cutOff + ": finished", call.done);
                assertEquals(phase + " " + cutOff + ": vehicles", 1, call.world.count(call.vehicleID));
                assertEquals(phase + " " + cutOff + ": trailers", 1, call.world.countTrailers());
                call.checkSafe();
                //Parked where it was put, the two hitch themselves together as they would anyway.
                checkHitched(call);
            }
        }
    }

    @Test
    public void cutOffWhilePlacedWithoutWhatItTowsStillSaysSo() {
        for (String cutOff : new String[] { "cancel", "fail" }) {
            //A chain, which it leaves where it was.
            Call call = towing(FAR);
            call.vehicle().moreTowed = 1;
            call.runTo(Phase.TELEPORT_SPAWN);
            if (cutOff.equals("cancel")) {
                call.job.cancel();
            } else {
                call.job.fail();
            }
            call.tick();
            assertTrue(cutOff + ": finished", call.done);
            assertTrue(cutOff + ": told what it towed was left", wasTold(call, LanguageSystem.INTERACT_PHONE_TRAILERSLEFT));
            call.checkSafe();
        }
    }

    @Test
    public void unloadedWhileHitchingLosesContact() {
        Call call = towing(FAR);
        call.runTo(Phase.HITCH);
        call.vehicle().valid = false;
        call.tick();
        assertTrue("finished", call.done);
        assertLastMessage(call, LanguageSystem.INTERACT_PHONE_LOSTCONTACT);
    }

    //-----CUT OFF WHILE PLANNING A FLIGHT, HITCHING, FOLLOWING OR WAITING-----

    /**Every way a call can be cut off: those in {@link #CUT_OFFS}, the caller getting in, and someone else getting in.**/
    private static final String[] ALL_CUT_OFFS = { "cancel", "logout", "fail", "caller gets in", "someone else gets in" };

    /**
     * Cuts the call off each way there is, with a fresh call set up each time, and checks it ended safe: parked with
     * nothing held on, or handed over to whoever got in, and the player told what they need to be.
     */
    private static void checkCutOffs(String state, Supplier<Call> setUp) {
        for (String cutOff : ALL_CUT_OFFS) {
            String what = state + ", " + cutOff;
            Call call = setUp.get();
            assertFalse(what + ": finished before being cut off", call.done);
            switch (cutOff) {
                case "cancel":
                    call.job.cancel();
                    break;
                case "logout":
                    call.world.players.remove(call.player.id);
                    break;
                case "fail":
                    call.job.fail();
                    break;
                case "caller gets in":
                    call.vehicle().riderID = call.player.id;
                    break;
                default:
                    call.vehicle().riderID = UUID.randomUUID();
                    break;
            }
            call.tick();
            assertTrue(what + ": finished", call.done);
            FakeSummonVehicle vehicle = call.vehicle();
            assertFalse(what + ": still driven", vehicle.isMarkedDriving());
            assertFalse(what + ": still flown", vehicle.isFlown());
            assertEquals(what + ": throttle", 0, vehicle.throttle, 0);
            assertFalse(what + ": ground autopilot still on", vehicle.isGroundAutopilotActive());
            if (cutOff.equals("fail")) {
                assertLastMessage(call, LanguageSystem.INTERACT_PHONE_FAILED);
            } else if (cutOff.equals("someone else gets in")) {
                assertLastMessage(call, LanguageSystem.INTERACT_PHONE_INUSE);
            }
            if (vehicle.riderID == null) {
                call.checkSafe();
            }
        }
    }

    @Test
    public void cutOffWhilePlanningAFlightLeavesItParked() {
        checkCutOffs("planning a flight from afar", () -> {
            Call call = aircraft(FAR, false);
            call.runTo(Phase.PLAN_FLIGHT);
            return call;
        });
        checkCutOffs("planning a flight nearby", () -> {
            Call call = aircraft(NEAR, false);
            call.runTo(Phase.PLAN_FLIGHT);
            return call;
        });
    }

    @Test
    public void cutOffWhileHitchingLeavesItParked() {
        checkCutOffs("hitching", () -> {
            Call call = towing(FAR);
            call.runTo(Phase.HITCH);
            return call;
        });
    }

    @Test
    public void cutOffWhilePlanningToFollowLeavesItParked() {
        checkCutOffs("planning to follow", () -> {
            Call call = openGround(FAR);
            startDriving(call);
            call.player.position.set(15.5, 0, 0.5);
            assertTrue("planning to follow", call.runUntil(() -> call.job.isPlanningToFollow()));
            return call;
        });
    }

    @Test
    public void cutOffWhileWaitingLeavesItParked() {
        checkCutOffs("waiting for the caller", () -> {
            Call call = openGround(FAR);
            stepIntoTheWay(call, STEP_IN_AHEAD);
            for (int i = 0; i < 40; ++i) {
                call.tick();
            }
            return call;
        });
        checkCutOffs("waiting for something in the road", () -> {
            Call call = openGround(FAR);
            putInTheWay(call, STEP_IN_AHEAD, 0);
            for (int i = 0; i < 40; ++i) {
                call.tick();
            }
            return call;
        });
        checkCutOffs("stopping short of a block put in its way", () -> {
            Call call = longDriveIn();
            putPillarInTheWay(call, 18);
            assertTrue("noticed", call.runUntil(() -> call.job.getRechecksBlocked() > 0));
            return call;
        });
    }

    //-----ARRIVAL MODES-----

    /**The arrival modes that end in a skid to the stop, which the autopilot can't pause.**/
    private static final ArrivalMode[] SKIDDING_MODES = { ArrivalMode.SKID, ArrivalMode.SCRIPTED };

    /**Flat open ground as {@link #openGround(double)}, with the car let arrive every way and called to arrive the way given.**/
    private static Call openGround(double distance, ArrivalMode mode) {
        FakeSummonWorld world = new FakeSummonWorld(FakeTerrain.flat(150));
        FakeSummonPlayer player = world.addPlayer(0.5, 0, 0.5);
        FakeSummonVehicle vehicle = world.addVehicle(car(), distance + 0.5, 0.5, 0);
        vehicle.allowedArrivalModesMask = ArrivalMode.ALL_MASK;
        return new Call(world, player, vehicle, mode);
    }

    /**Runs a call until the vehicle is skidding to its stop, failing if it never does.**/
    private static void runToSkid(Call call) {
        assertTrue("skidding", call.runUntil(() -> isSkidding(call)));
    }

    /**True if the vehicle is skidding to its stop.  It isn't there at all while it's being moved.**/
    private static boolean isSkidding(Call call) {
        FakeSummonVehicle vehicle = call.vehicle();
        return vehicle != null && vehicle.isInTerminalSkid();
    }

    /**The index of the route's pose nearest the vehicle.**/
    private static int nearestPose(Call call) {
        Route route = call.job.getRoute();
        Point3D position = call.vehicle().getPosition();
        int nearest = 0;
        for (int i = 0; i < route.poses.size(); ++i) {
            Route.Pose pose = route.poses.get(i);
            if (Math.hypot(pose.x - position.x, pose.z - position.z) < Math.hypot(route.poses.get(nearest).x - position.x, route.poses.get(nearest).z - position.z)) {
                nearest = i;
            }
        }
        return nearest;
    }

    @Test
    public void skiddingModesSkidToAStopByThePlayer() {
        for (ArrivalMode mode : SKIDDING_MODES) {
            Call call = openGround(FAR, mode);
            boolean[] skidded = { false };
            call.runUntil(() -> {
                skidded[0] |= isSkidding(call);
                return false;
            });
            assertTrue(mode + ": finished", call.done);
            assertTrue(mode + ": skidded", skidded[0]);
            assertLastMessage(call, LanguageSystem.INTERACT_PHONE_ARRIVED);
            assertTrue(mode + ": near the player, " + call.distanceToPlayer(), call.distanceToPlayer() < ARRIVED_DISTANCE);
            assertFalse(mode + ": ground autopilot still on", call.vehicle().isGroundAutopilotActive());
            call.checkSafe();
        }
    }

    @Test
    public void cutOffWhileSkiddingLeavesItParked() {
        for (ArrivalMode mode : SKIDDING_MODES) {
            checkCutOffs(mode + " skidding to a stop", () -> {
                Call call = openGround(FAR, mode);
                runToSkid(call);
                call.tick();
                return call;
            });
        }
    }

    @Test
    public void cutOffWhileDrivingScriptedLeavesItParked() {
        checkCutOffs("driving scripted", () -> {
            Call call = openGround(FAR, ArrivalMode.SCRIPTED);
            call.runTo(Phase.SCRIPTED_DRIVE);
            for (int i = 0; i < 10; ++i) {
                call.tick();
            }
            return call;
        });
        checkCutOffs("waiting while driving scripted", () -> {
            Call call = openGround(FAR, ArrivalMode.SCRIPTED);
            stepIntoTheWay(call, Phase.SCRIPTED_DRIVE, 1, SCRIPTED_STEP_IN_AHEAD);
            for (int i = 0; i < 40; ++i) {
                call.tick();
            }
            return call;
        });
    }

    @Test
    public void unloadedWhileSkiddingOrDrivingScriptedLosesContact() {
        for (ArrivalMode mode : SKIDDING_MODES) {
            for (boolean skidding : new boolean[] { false, true }) {
                Call call = openGround(FAR, mode);
                if (skidding) {
                    runToSkid(call);
                } else {
                    call.runTo(mode == ArrivalMode.SCRIPTED ? Phase.SCRIPTED_DRIVE : Phase.DRIVE);
                }
                call.vehicle().valid = false;
                call.tick();
                assertTrue(mode + (skidding ? " skidding" : " driving") + ": finished", call.done);
                assertLastMessage(call, LanguageSystem.INTERACT_PHONE_LOSTCONTACT);
            }
        }
    }

    /**
     * How far ahead the player steps into the way of a scripted drive, in blocks: further than the autopilot takes to
     * stop from the speed it drives in at, as {@link #STEP_IN_AHEAD} is for a driven one.
     */
    private static final double SCRIPTED_STEP_IN_AHEAD = 20;

    @Test
    public void callerSteppingIntoTheWayIsWaitedForWhenScripted() {
        Call call = openGround(FAR, ArrivalMode.SCRIPTED);
        Point3D from = stepIntoTheWay(call, Phase.SCRIPTED_DRIVE, 1, SCRIPTED_STEP_IN_AHEAD);
        double nearest = Double.MAX_VALUE;
        for (int i = 0; i < 20 * 8; ++i) {
            call.tick();
            assertFalse("finished while they were in the way", call.done);
            nearest = Math.min(nearest, nearestToPlayer(call));
        }
        assertEquals("waiting", Phase.SCRIPTED_DRIVE, call.job.getPhase());
        assertEquals("stopped", 0, call.vehicle().getSpeed(), 0.05);
        assertTrue("came " + nearest + " from them", nearest > PLAYER_RADIUS);
        call.player.position.set(from.x, from.y, from.z);
        call.finish();
        assertLastMessage(call, LanguageSystem.INTERACT_PHONE_ARRIVED);
        assertTrue("near the player, " + call.distanceToPlayer(), call.distanceToPlayer() < ARRIVED_DISTANCE);
        call.checkSafe();
    }

    /**How far ahead of the front of a skidding vehicle the player steps into its way, in blocks.**/
    private static final double SKID_STEP_IN_AHEAD = 2.5;

    @Test
    public void callerSteppingIntoASkidIsNotRunOver() {
        for (ArrivalMode mode : SKIDDING_MODES) {
            Call call = openGround(FAR, mode);
            runToSkid(call);
            //Onto the route just ahead of it, too near to stop by braking: a skid can't, but it can be cut short.
            Route route = call.job.getRoute();
            int ahead = (int) Math.ceil((call.vehicle().type.shape.front + SKID_STEP_IN_AHEAD) / 0.5);
            Route.Pose pose = route.poses.get(Math.min(route.poses.size() - 1, nearestPose(call) + ahead));
            Point3D from = call.player.position.copy();
            call.player.position.set(pose.x, pose.y, pose.z);
            double nearest = Double.MAX_VALUE;
            for (int i = 0; i < 20 * 4; ++i) {
                call.tick();
                assertFalse(mode + ": finished while they were in the way", call.done);
                nearest = Math.min(nearest, nearestToPlayer(call));
            }
            assertTrue(mode + ": came " + nearest + " from them", nearest > PLAYER_RADIUS);
            assertEquals(mode + ": stopped", 0, call.vehicle().getSpeed(), 0.05);
            //They step back.  It drives on and pulls up by them.
            call.player.position.set(from.x, from.y, from.z);
            call.finish();
            assertLastMessage(call, LanguageSystem.INTERACT_PHONE_ARRIVED);
            assertTrue(mode + ": near the player, " + call.distanceToPlayer(), call.distanceToPlayer() < ARRIVED_DISTANCE);
            call.checkSafe();
        }
    }

    @Test
    public void terminalSkidSwingAndStartDistance() {
        //How far the tail swings, which is kept clear in a skid, and how far out a skid starts.
        SummonScenarios.Vehicle car = car();
        assertTrue("tail swings", TerminalSkid.getTailSwing(car.shape, 65) > 1);
        assertEquals("no swing straight", 0, TerminalSkid.getTailSwing(car.shape, 0), 0);
        assertEquals("pack's distance", 9, TerminalSkid.getTriggerDistance(20, 9, 10), 0);
        assertEquals("near enough", TerminalSkid.MIN_TRIGGER_DISTANCE, TerminalSkid.getTriggerDistance(1, 0, 10), 0);
        assertEquals("not too far", TerminalSkid.MAX_TRIGGER_DISTANCE, TerminalSkid.getTriggerDistance(40, 0, 10), 0);
    }

    @Test
    public void scriptedDriveStoppedOnTheWayIsStuckNotArrived() {
        //The autopilot goes on along its route whether or not the vehicle can, so being held back mustn't count as arriving.
        Call call = openGround(FAR, ArrivalMode.SCRIPTED);
        call.runTo(Phase.SCRIPTED_DRIVE);
        for (int i = 0; i < 10; ++i) {
            call.tick();
        }
        call.vehicle().jammed = true;
        call.finish();
        assertTrue("replanned", call.phasesSeen.contains(Phase.REPLAN));
        assertLastMessage(call, LanguageSystem.INTERACT_PHONE_STUCKTELEPORT);
        call.vehicle().jammed = false;
        assertTrue("near the player, " + call.distanceToPlayer(), call.distanceToPlayer() < ARRIVED_DISTANCE + PLACEMENT_EXTRA);
        call.checkSafe();
    }
}
