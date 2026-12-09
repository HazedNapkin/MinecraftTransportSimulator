package minecrafttransportsimulator.systems.summoning;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import java.util.UUID;

import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import minecrafttransportsimulator.systems.LanguageSystem;
import minecrafttransportsimulator.systems.navigation.FakeTerrain;

/**
 * Tests what {@link VehicleSummonManager} decides about calls, in a {@link FakeSummonWorld}: who is told when a call
 * is taken over.
 *
 * @author HazedNapkin
 */
public class VehicleSummonManagerTest {
    private FakeSummonWorld world;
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
}
