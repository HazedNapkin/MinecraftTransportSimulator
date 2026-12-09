package minecrafttransportsimulator.systems.summoning;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import java.util.UUID;

import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import minecrafttransportsimulator.systems.LanguageSystem;
import minecrafttransportsimulator.systems.navigation.FakeTerrain;

/**
 * Tests what {@link VehicleSummonManager} decides about calls, in {@link FakeSummonWorld}s: who is told when a call
 * is taken over, how search time is shared between calls, and how long a player waits between calls.
 *
 * @author HazedNapkin
 */
public class VehicleSummonManagerTest {
    /**Longest the calls here should take, in server ticks.**/
    private static final int MAX_TICKS = 20 * 180;

    private FakeSummonWorld world;
    private FakeSummonWorld otherWorld;
    private FakeSummonPlayer first;
    private FakeSummonPlayer second;
    private UUID vehicleID;

    @Before
    public void setUp() {
        world = new FakeSummonWorld(FakeTerrain.flat(50));
        first = world.addPlayer(0.5, 0, 0.5);
        second = world.addPlayer(10.5, 0, 0.5);
        vehicleID = world.addVehicle(SummonScenarios.vehicle("car"), 20.5, 0.5, 0).phoneID;
    }

    @After
    public void tearDown() {
        //The manager's calls are shared by every test, so leave none behind.
        VehicleSummonManager.endCall(vehicleID, null);
        VehicleSummonManager.endCalls(world);
        if (otherWorld != null) {
            VehicleSummonManager.endCalls(otherWorld);
        }
    }

    @Test
    public void someoneElseCallingTellsTheFirstCaller() {
        VehicleSummonManager.startCall(world, first.id, vehicleID, "car");
        VehicleSummonManager.startCall(world, second.id, vehicleID, "car");
        assertEquals(LanguageSystem.INTERACT_PHONE_OTHERCALLER.key, first.lastMessage().key);
        assertTrue("told the new caller", second.messages.isEmpty());
    }

    @Test
    public void someoneElseStoppingTellsTheFirstCaller() {
        VehicleSummonManager.startCall(world, first.id, vehicleID, "car");
        VehicleSummonManager.endCall(vehicleID, second.id);
        assertEquals(LanguageSystem.INTERACT_PHONE_OTHERCALLER.key, first.lastMessage().key);
    }

    @Test
    public void callingAgainIsSilent() {
        VehicleSummonManager.startCall(world, first.id, vehicleID, "car");
        VehicleSummonManager.startCall(world, first.id, vehicleID, "car");
        VehicleSummonManager.endCall(vehicleID, first.id);
        assertNull(first.lastMessage());
    }

    @Test
    public void callerWhoHasLeftIsNotTold() {
        VehicleSummonManager.startCall(world, first.id, vehicleID, "car");
        world.players.remove(first.id);
        VehicleSummonManager.startCall(world, second.id, vehicleID, "car");
        assertNull(first.lastMessage());
    }

    //-----SEARCH TIME-----

    @Test
    public void searchTimeIsSharedEvenlyButNeverBelowTheMinimum() {
        assertEquals(5_000_000, VehicleSummonManager.getSearchTime(10_000_000, 2));
        assertEquals(10_000_000, VehicleSummonManager.getSearchTime(10_000_000, 0));
        assertEquals(VehicleSummonManager.MIN_SEARCH_TIME, VehicleSummonManager.getSearchTime(100_000, 4));
        assertEquals(VehicleSummonManager.MIN_SEARCH_TIME, VehicleSummonManager.getSearchTime(-3_000_000, 1));
    }

    @Test
    public void callsInEveryWorldGetPlannedWithNoTimeToShare() {
        //With no search time at all, only the minimum each call gets can plan them.
        otherWorld = new FakeSummonWorld(FakeTerrain.flat(150));
        FakeSummonPlayer otherPlayer = otherWorld.addPlayer(0.5, 0, 0.5);
        UUID otherVehicleID = otherWorld.addVehicle(SummonScenarios.vehicle("car"), 100.5, 0.5, 0).phoneID;
        VehicleSummonManager.startCall(world, first.id, vehicleID, "car");
        VehicleSummonManager.startCall(otherWorld, otherPlayer.id, otherVehicleID, "car");
        for (int i = 0; i < MAX_TICKS && (VehicleSummonManager.isCalled(vehicleID) || VehicleSummonManager.isCalled(otherVehicleID)); ++i) {
            VehicleSummonManager.tickCalls(world, 0);
            world.tick();
            VehicleSummonManager.tickCalls(otherWorld, 0);
            otherWorld.tick();
        }
        assertFalse("first world's call finished", VehicleSummonManager.isCalled(vehicleID));
        assertFalse("other world's call finished", VehicleSummonManager.isCalled(otherVehicleID));
        assertEquals(LanguageSystem.INTERACT_PHONE_ARRIVED.key, first.lastMessage().key);
        assertEquals(LanguageSystem.INTERACT_PHONE_ARRIVED.key, otherPlayer.lastMessage().key);
    }

    @Test
    public void drivingCallsDoNotDiluteSearchTime() {
        //Start a driving call first and advance it into DRIVE, then start a second call that plans.
        VehicleSummonManager.startCall(world, first.id, vehicleID, "car");
        for (int i = 0; i < 40 && VehicleSummonManager.isCalled(vehicleID); ++i) {
            VehicleSummonManager.tickCalls(world, 100_000_000);
            world.tick();
            if (VehicleSummonManager.getJob(vehicleID) != null && VehicleSummonManager.getJob(vehicleID).getPhase() == VehicleSummonJob.Phase.DRIVE) {
                break;
            }
        }
        assertEquals(VehicleSummonJob.Phase.DRIVE, VehicleSummonManager.getJob(vehicleID).getPhase());
        assertFalse("driving job isn't searching", VehicleSummonManager.getJob(vehicleID).isSearching());

        UUID secondVehicleID = world.addVehicle(SummonScenarios.vehicle("car"), 30.5, 0.5, 0).phoneID;
        VehicleSummonManager.startCall(world, second.id, secondVehicleID, "car");
        //First tick moves it from LOCATE to PLAN_GROUND.
        VehicleSummonManager.tickCalls(world, 100_000_000);
        world.tick();
        assertTrue("planning job is searching", VehicleSummonManager.getJob(secondVehicleID).isSearching());
        //Next tick gives the single searching job the full budget (not split with the driving job).
        VehicleSummonManager.tickCalls(world, 500_000_000);
        assertEquals(VehicleSummonJob.Phase.DRIVE, VehicleSummonManager.getJob(secondVehicleID).getPhase());
    }
    //-----COOLDOWN-----

    @Test
    public void callingAgainMustWaitForTheCooldown() {
        assertEquals(0, VehicleSummonManager.useCooldown(first.id, 100));
        assertEquals(100, VehicleSummonManager.useCooldown(first.id, 100));
        assertEquals("another player", 0, VehicleSummonManager.useCooldown(second.id, 100));
        //The first tick only starts the count.
        for (int i = 0; i < 41; ++i) {
            VehicleSummonManager.tickCalls(world, 0);
        }
        assertEquals(60, VehicleSummonManager.useCooldown(first.id, 100));
        for (int i = 0; i < 60; ++i) {
            VehicleSummonManager.tickCalls(world, 0);
        }
        assertEquals(0, VehicleSummonManager.useCooldown(first.id, 100));
        assertEquals(100, VehicleSummonManager.useCooldown(first.id, 100));
    }

    @Test
    public void noCooldownNeverWaits() {
        assertEquals(0, VehicleSummonManager.useCooldown(first.id, 0));
        assertEquals(0, VehicleSummonManager.useCooldown(first.id, 0));
    }

    @Test
    public void refusedCallRefundsCooldown() {
        world.get(vehicleID).outOfFuel = true;
        assertEquals(0, VehicleSummonManager.useCooldown(first.id, 100));
        VehicleSummonManager.startCall(world, first.id, vehicleID, "car");
        VehicleSummonManager.tickCalls(world, 10_000_000);
        assertFalse("refused call ended", VehicleSummonManager.isCalled(vehicleID));
        assertEquals(LanguageSystem.INTERACT_PHONE_NOFUEL.key, first.lastMessage().key);
        assertEquals("cooldown refunded", 0, VehicleSummonManager.useCooldown(first.id, 100));
    }
}
