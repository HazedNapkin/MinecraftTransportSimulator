package minecrafttransportsimulator.systems.summoning;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.util.Arrays;
import java.util.Collections;
import org.junit.Before;
import org.junit.Test;

import minecrafttransportsimulator.systems.LanguageSystem;
import minecrafttransportsimulator.systems.navigation.FakeTerrain;
import minecrafttransportsimulator.systems.navigation.GroundAutopilot;

/**
 * Tests {@link ArrivalMode}, Option A (terminal skid) and Option B (full scripted ground autopilot)
 * in {@link VehicleSummonJob}, including mode validation, fallbacks, cues and cancellation.
 *
 * @author HazedNapkin
 */
public class ArrivalModesTest {
    private static final long TICK_BUDGET = 20_000_000L;

    @Before
    public void resetMemory() {
        VehicleSummonJob.forgetDriving();
    }

    @Test
    public void defaultModeHasNoSkidEnabled() {
        int mask = ArrivalMode.maskFromDefinition(null, null);
        assertEquals(ArrivalMode.DEFAULT_MASK, mask);
        assertEquals(1, ArrivalMode.countAllowed(mask));
        assertTrue(ArrivalMode.NORMAL.isAllowedIn(mask));
        assertFalse(ArrivalMode.SKID.isAllowedIn(mask));
        assertFalse(ArrivalMode.SCRIPTED.isAllowedIn(mask));
        assertEquals(ArrivalMode.NORMAL, ArrivalMode.SKID.resolveAllowed(mask, ArrivalMode.NORMAL));
        assertEquals(ArrivalMode.NORMAL, ArrivalMode.NORMAL.nextAllowed(mask));
    }

    @Test
    public void cyclesOnlyAllowedModes() {
        int mask = ArrivalMode.maskFromDefinition("normal", Arrays.asList("normal", "scripted"));
        assertEquals(2, ArrivalMode.countAllowed(mask));
        assertTrue(ArrivalMode.NORMAL.isAllowedIn(mask));
        assertFalse(ArrivalMode.SKID.isAllowedIn(mask));
        assertTrue(ArrivalMode.SCRIPTED.isAllowedIn(mask));
        assertEquals(ArrivalMode.SCRIPTED, ArrivalMode.NORMAL.nextAllowed(mask));
        assertEquals(ArrivalMode.NORMAL, ArrivalMode.SCRIPTED.nextAllowed(mask));

        int allMask = ArrivalMode.maskFromDefinition("skid", Arrays.asList("normal", "scripted"));
        assertEquals(3, ArrivalMode.countAllowed(allMask));
        assertEquals(ArrivalMode.SKID, ArrivalMode.NORMAL.nextAllowed(allMask));
        assertEquals(ArrivalMode.SCRIPTED, ArrivalMode.SKID.nextAllowed(allMask));
        assertEquals(ArrivalMode.NORMAL, ArrivalMode.SCRIPTED.nextAllowed(allMask));
    }

    @Test
    public void optionASkidArrivesCleanlyAndTriggersCues() {
        FakeSummonWorld world = new FakeSummonWorld(FakeTerrain.flat(150));
        FakeSummonPlayer player = world.addPlayer(0.5, 0, 0.5);
        FakeSummonVehicle vehicle = world.addVehicle(SummonScenarios.vehicle("car"), 60.5, 0.5, 0);
        vehicle.allowedArrivalModesMask = ArrivalMode.ALL_MASK;
        vehicle.defaultArrivalMode = ArrivalMode.SKID;

        VehicleSummonJob job = new VehicleSummonJob(world, player.id, vehicle.phoneID, "Batmobile", ArrivalMode.SKID);
        boolean enteredSkid = false;
        boolean done = false;
        for (int i = 0; i < 600 && !done; ++i) {
            done = job.tick(TICK_BUDGET);
            if (job.getPhase() == VehicleSummonJob.Phase.SKID) {
                enteredSkid = true;
            }
            world.tick();
        }
        assertTrue("Expected Option A to enter Phase.SKID", enteredSkid);
        assertTrue("Expected Option A summon to finish", done);
        FakeSummonVehicle arrived = (FakeSummonVehicle) world.getLoadedVehicle(vehicle.phoneID);
        assertEquals(LanguageSystem.INTERACT_PHONE_ARRIVED, player.lastMessage());
        assertFalse("Ground autopilot should be stopped after arrival", arrived.isGroundAutopilotActive());
        assertTrue("Vehicle should be parked after skid arrival", arrived.isParked());
        assertEquals(1, arrived.arrivalCuesTriggered);
        assertTrue("Vehicle should stop near the player", Math.hypot(arrived.getPosition().x - player.position.x, arrived.getPosition().z - player.position.z) < 6.0);
    }

    @Test
    public void optionBScriptedArrivesAndSyncsToClients() {
        FakeSummonWorld world = new FakeSummonWorld(FakeTerrain.flat(150));
        FakeSummonPlayer player = world.addPlayer(0.5, 0, 0.5);
        FakeSummonVehicle vehicle = world.addVehicle(SummonScenarios.vehicle("car"), 60.5, 0.5, 0);
        vehicle.allowedArrivalModesMask = ArrivalMode.ALL_MASK;

        VehicleSummonJob job = new VehicleSummonJob(world, player.id, vehicle.phoneID, "Batmobile", ArrivalMode.SCRIPTED);
        boolean enteredScripted = false;
        boolean done = false;
        for (int i = 0; i < 600 && !done; ++i) {
            done = job.tick(TICK_BUDGET);
            if (job.getPhase() == VehicleSummonJob.Phase.SCRIPTED_DRIVE) {
                enteredScripted = true;
            }
            world.tick();
        }
        assertTrue("Expected Option B to enter Phase.SCRIPTED_DRIVE", enteredScripted);
        assertTrue("Expected Option B summon to finish", done);
        FakeSummonVehicle arrived = (FakeSummonVehicle) world.getLoadedVehicle(vehicle.phoneID);
        assertEquals(LanguageSystem.INTERACT_PHONE_ARRIVED, player.lastMessage());
        assertFalse("Ground autopilot should be stopped after arrival", arrived.isGroundAutopilotActive());
        assertTrue("Vehicle should be parked after scripted arrival", arrived.isParked());
        assertTrue("Scripted route should have been synced to clients", arrived.scriptedSyncs >= 1);
        assertEquals(1, arrived.arrivalCuesTriggered);
    }

    @Test
    public void disallowedSkidFallsBackToNormal() {
        FakeSummonWorld world = new FakeSummonWorld(FakeTerrain.flat(150));
        FakeSummonPlayer player = world.addPlayer(0.5, 0, 0.5);
        FakeSummonVehicle vehicle = world.addVehicle(SummonScenarios.vehicle("car"), 60.5, 0.5, 0);
        //Default allowedArrivalModesMask is NORMAL only.
        assertEquals(ArrivalMode.DEFAULT_MASK, vehicle.allowedArrivalModesMask);

        VehicleSummonJob job = new VehicleSummonJob(world, player.id, vehicle.phoneID, "Sedan", ArrivalMode.SKID);
        boolean enteredSkid = false;
        boolean done = false;
        for (int i = 0; i < 800 && !done; ++i) {
            done = job.tick(TICK_BUDGET);
            if (job.getPhase() == VehicleSummonJob.Phase.SKID || job.getPhase() == VehicleSummonJob.Phase.SCRIPTED_DRIVE) {
                enteredSkid = true;
            }
            world.tick();
        }
        assertFalse("Disallowed skid mode must fall back to NORMAL", enteredSkid);
        assertTrue("Normal fallback summon should finish", done);
        assertEquals(ArrivalMode.NORMAL, job.arrivalMode);
        assertEquals(LanguageSystem.INTERACT_PHONE_ARRIVED, player.lastMessage());
    }

    @Test
    public void cancelMidScriptedStopsAutopilotAndParks() {
        FakeSummonWorld world = new FakeSummonWorld(FakeTerrain.flat(150));
        FakeSummonPlayer player = world.addPlayer(0.5, 0, 0.5);
        FakeSummonVehicle vehicle = world.addVehicle(SummonScenarios.vehicle("car"), 60.5, 0.5, 0);
        vehicle.allowedArrivalModesMask = ArrivalMode.ALL_MASK;

        VehicleSummonJob job = new VehicleSummonJob(world, player.id, vehicle.phoneID, "Batmobile", ArrivalMode.SCRIPTED);
        for (int i = 0; i < 200 && job.getPhase() != VehicleSummonJob.Phase.SCRIPTED_DRIVE; ++i) {
            job.tick(TICK_BUDGET);
            world.tick();
        }
        assertEquals(VehicleSummonJob.Phase.SCRIPTED_DRIVE, job.getPhase());
        job.cancel();
        FakeSummonVehicle active = (FakeSummonVehicle) world.getLoadedVehicle(vehicle.phoneID);
        assertFalse("Cancel must stop ground autopilot", active.isGroundAutopilotActive());
        assertTrue("Cancel must park vehicle", active.isParked());
    }

    @Test
    public void skidDurationStaysWithinBounds() {
        double shortSkid = GroundAutopilot.computeSkidDurationTicks(1.0, 4.0, 10.0);
        double longSkid = GroundAutopilot.computeSkidDurationTicks(30.0, 20.0, 6.0);
        assertTrue(shortSkid >= 12 && shortSkid <= 55);
        assertTrue(longSkid >= 12 && longSkid <= 55);
        assertEquals(ArrivalMode.NORMAL, ArrivalMode.fromId("unknown"));
        assertEquals(ArrivalMode.DEFAULT_MASK, ArrivalMode.maskFromDefinition("", Collections.emptyList()));
    }
}
