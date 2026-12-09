package minecrafttransportsimulator.systems.summoning;

import java.util.ArrayList;
import java.util.HashSet;
import java.util.Iterator;
import java.util.List;
import java.util.Map;
import java.util.Set;
import java.util.UUID;
import java.util.concurrent.ConcurrentHashMap;

import minecrafttransportsimulator.entities.instances.EntityVehicleF_Physics;
import minecrafttransportsimulator.mcinterface.AWrapperWorld;
import minecrafttransportsimulator.mcinterface.IWrapperItemStack;
import minecrafttransportsimulator.mcinterface.IWrapperPlayer;
import minecrafttransportsimulator.mcinterface.InterfaceManager;
import minecrafttransportsimulator.packets.instances.PacketVehiclePhoneAction.PhoneAction;
import minecrafttransportsimulator.systems.LanguageSystem;
import minecrafttransportsimulator.systems.summoning.VehiclePhone.PhoneEntry;

/**
 * Runs vehicle phone calls on the server.  One job per vehicle; calling a vehicle that's already on its
 * way restarts its call.
 *
 * @author HazedNapkin
 */
public final class VehicleSummonManager {
    /**
     * Most time all calls together may spend searching for spots and routes each server tick, in
     * nanoseconds.  However many players are calling vehicles, this is all the time they get.  A ground
     * vehicle's route takes about 200ms to plan, so this has it on its way in about a second.
     */
    private static final long SEARCH_TIME_PER_TICK = 10_000_000;
    private static final Map<UUID, VehicleSummonJob> jobs = new ConcurrentHashMap<>();
    /**What the jobs see of each world with calls in it.**/
    private static final Map<AWrapperWorld, WrapperSummonWorld> summonWorlds = new ConcurrentHashMap<>();
    /**Worlds ticked so far this server tick, and the search time left in it.**/
    private static final Set<AWrapperWorld> worldsTicked = new HashSet<>();
    private static long searchTimeLeft = SEARCH_TIME_PER_TICK;
    /**Which call goes first each tick, rotating so none of them always gets what's left over.**/
    private static int firstJob;

    private VehicleSummonManager() {
    }

    /**Handles a button press from the phone GUI.  Server only.**/
    public static void handleAction(AWrapperWorld world, IWrapperPlayer player, PhoneAction action, UUID vehicleID) {
        //Only act on vehicles registered on the phone the player is actually holding.
        if (!VehiclePhone.isPhone(player.getHeldItem())) {
            return;
        }
        IWrapperItemStack stack = player.getHeldStack();
        List<PhoneEntry> entries = VehiclePhone.getEntries(stack);
        PhoneEntry entry = null;
        for (PhoneEntry possibleEntry : entries) {
            if (possibleEntry.vehicleID.equals(vehicleID)) {
                entry = possibleEntry;
                break;
            }
        }
        if (entry == null) {
            return;
        }

        switch (action) {
            case SUMMON: {
                startCall(getSummonWorld(world), player.getID(), vehicleID, entry.name);
                break;
            }
            case STOP: {
                VehicleSummonJob existing = endCall(vehicleID, player.getID());
                VehiclePhone.message(player, existing != null ? LanguageSystem.INTERACT_PHONE_CANCELLED : LanguageSystem.INTERACT_PHONE_NOTCALLED, entry.name);
                break;
            }
            case REMOVE: {
                endCall(vehicleID, player.getID());
                entries.remove(entry);
                VehiclePhone.setEntries(stack, entries);
                VehiclePhone.message(player, LanguageSystem.INTERACT_PHONE_REMOVED, entry.name);
                break;
            }
        }
    }

    /**Starts a call to the vehicle for the player, in place of any call it's already on.**/
    static void startCall(ISummonWorld world, UUID playerID, UUID vehicleID, String name) {
        endCall(vehicleID, playerID);
        jobs.put(vehicleID, new VehicleSummonJob(world, playerID, vehicleID, name));
    }

    /**
     * Ends any call the vehicle is on, for the player with the ID calling, stopping or removing it.  If someone else
     * made that call, tells them it's over, as otherwise their vehicle just stops.  Returns the call ended, or null.
     */
    static VehicleSummonJob endCall(UUID vehicleID, UUID byPlayerID) {
        VehicleSummonJob existing = jobs.remove(vehicleID);
        if (existing != null) {
            existing.cancel();
            if (!existing.playerID.equals(byPlayerID)) {
                ISummonPlayer caller = existing.world.getPlayer(existing.playerID);
                if (caller != null) {
                    caller.message(LanguageSystem.INTERACT_PHONE_OTHERCALLER, existing.name);
                }
            }
        }
        return existing;
    }

    /**Called at the start of every server tick for each world.**/
    public static void tickWorld(AWrapperWorld world) {
        //Every world ticks once a server tick, so seeing one again means a new server tick has started.
        if (!worldsTicked.add(world)) {
            worldsTicked.clear();
            worldsTicked.add(world);
            searchTimeLeft = SEARCH_TIME_PER_TICK;
            ++firstJob;
        }

        //Share the search time left evenly between this world's calls.  Time one doesn't use goes to the rest.
        List<VehicleSummonJob> worldJobs = new ArrayList<>();
        ISummonWorld summonWorld = summonWorlds.get(world);
        for (VehicleSummonJob job : jobs.values()) {
            if (job.world == summonWorld) {
                worldJobs.add(job);
            }
        }
        for (int i = 0; i < worldJobs.size(); ++i) {
            VehicleSummonJob job = worldJobs.get((firstJob + i) % worldJobs.size());
            long startTime = System.nanoTime();
            boolean done;
            try {
                done = job.tick(Math.max(0, searchTimeLeft / (worldJobs.size() - i)));
            } catch (RuntimeException e) {
                //A bug in one call mustn't take the server tick down with it, or leave the vehicle driving with no one at the wheel.
                InterfaceManager.coreInterface.logError("Vehicle summon failed, stopping it: " + e);
                e.printStackTrace();
                job.fail();
                done = true;
            }
            searchTimeLeft -= System.nanoTime() - startTime;
            if (done) {
                jobs.remove(job.vehicleID, job);
            }
        }
    }

    /**Called every vehicle tick, on both sides, just before the vehicle is moved.**/
    public static void onVehicleTick(EntityVehicleF_Physics vehicle) {
        if (!vehicle.world.isClient()) {
            if (vehicle.ticksExisted % 20 == 0) {
                if (vehicle.getOrCreateVariable(VehiclePhone.VAR_DRIVING).isActive && !jobs.containsKey(VehiclePhone.getPhoneID(vehicle))) {
                    //Left driving by a call that no longer exists, like one cut off by the vehicle unloading.  Park it.
                    new WrapperSummonVehicle(vehicle).park();
                }
                boolean held = vehicle.getOrCreateVariable(VehiclePhone.VAR_FLY_HELD).isActive;
                if (!held && vehicle.getOrCreateVariable(VehicleSummonFlight.VAR_ACTIVE).isActive && !jobs.containsKey(VehiclePhone.getPhoneID(vehicle))) {
                    //Flight left on from a call that no longer exists, like one cut off by a restart.  Hold it where it is.
                    VehiclePhone.holdInAir(vehicle);
                } else if (held && VehiclePhone.hasPlayerRider(vehicle)) {
                    //A player has got into an aircraft a call left in the sky.  Give it back to them.
                    VehiclePhone.releaseHold(vehicle);
                }
            }
        }
        VehicleSummonFlight.apply(vehicle);
    }

    /**What jobs in the world see of it, made the first time it's asked for.**/
    private static WrapperSummonWorld getSummonWorld(AWrapperWorld world) {
        return summonWorlds.computeIfAbsent(world, WrapperSummonWorld::new);
    }

    /**Called when a server world unloads.  Leaves any vehicles on their way safe, and saves where vehicles are.**/
    public static void onWorldUnload(AWrapperWorld world) {
        ISummonWorld summonWorld = summonWorlds.remove(world);
        Iterator<VehicleSummonJob> iterator = jobs.values().iterator();
        while (iterator.hasNext()) {
            VehicleSummonJob job = iterator.next();
            if (job.world == summonWorld) {
                job.cancel();
                iterator.remove();
            }
        }
        VehicleLocationTracker.onWorldUnload(world);
        worldsTicked.remove(world);
    }
}
