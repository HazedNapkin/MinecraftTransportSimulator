package minecrafttransportsimulator.systems.summoning;

import java.util.ArrayList;
import java.util.HashMap;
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
import minecrafttransportsimulator.systems.ConfigSystem;
import minecrafttransportsimulator.systems.LanguageSystem;
import minecrafttransportsimulator.systems.navigation.FlightAutopilot;
import minecrafttransportsimulator.systems.navigation.GroundAutopilot;
import minecrafttransportsimulator.systems.summoning.VehiclePhone.PhoneEntry;

/**
 * Runs vehicle phone calls on the server.  One job per vehicle; calling a vehicle that's already on its
 * way restarts its call.
 *
 * @author HazedNapkin
 */
public final class VehicleSummonManager {
    /**
     * Least the summonSearchTime config may set the search time all calls share each server tick to, in milliseconds.
     * A ground vehicle's route takes 4 to 154 ms of searching to plan, so at 1 ms a tick the slowest still sets off in
     * under ten seconds.
     */
    private static final int MIN_SEARCH_TIME_PER_TICK = 1;
    /**
     * Least search time each call gets every tick, in nanoseconds, even when the calls before it have used up the
     * tick's share.  Small enough that many calls at once barely slow the server, and enough for a planner to make
     * some progress, so no call waits on the others to finish: half a millisecond.
     */
    static final long MIN_SEARCH_TIME = 500_000;
    private static final Map<UUID, VehicleSummonJob> jobs = new ConcurrentHashMap<>();
    /**What the jobs see of each world.**/
    private static final Map<AWrapperWorld, WrapperSummonWorld> summonWorlds = new ConcurrentHashMap<>();
    /**Worlds ticked so far this server tick, and the search time left in it.**/
    private static final Set<ISummonWorld> worldsTicked = new HashSet<>();
    private static long searchTimeLeft;
    /**Which call goes first each tick, rotating so none of them always gets what's left over.**/
    private static int firstJob;
    /**Server ticks counted so far, and the tick each player last called a vehicle on, for the summonCooldown config.**/
    private static long serverTicks;
    private static final Map<UUID, Long> lastCalls = new HashMap<>();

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
                if (!ConfigSystem.settings.general.summonEnabled.value) {
                    VehiclePhone.message(player, LanguageSystem.INTERACT_PHONE_DISABLED, entry.name);
                    break;
                }
                long cooldownLeft = useCooldown(player.getID(), ConfigSystem.settings.general.summonCooldown.value * 20L);
                if (cooldownLeft > 0) {
                    VehiclePhone.message(player, LanguageSystem.INTERACT_PHONE_COOLDOWN, (cooldownLeft + 19) / 20);
                    break;
                }
                startCall(getSummonWorld(world), player.getID(), vehicleID, entry.name, entry.mode);
                break;
            }
            case CYCLE_MODE: {
                EntityVehicleF_Physics loaded = VehiclePhone.getLoadedVehicle(world, vehicleID);
                if (loaded != null) {
                    entry.allowedModesMask = VehiclePhone.getAllowedArrivalModesMask(loaded);
                }
                if (ArrivalMode.countAllowed(entry.allowedModesMask) > 1) {
                    entry.mode = entry.mode.nextAllowed(entry.allowedModesMask);
                    VehiclePhone.setEntries(stack, entries);
                }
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

    /**
     * Checks whether the player may call a vehicle yet, with the cooldown in ticks between their calls, and if they
     * may, starts their cooldown again.  Returns how many ticks they must still wait, or 0 if they may call now.
     */
    static long useCooldown(UUID playerID, long cooldownTicks) {
        if (cooldownTicks <= 0) {
            return 0;
        }
        Long lastCall = lastCalls.get(playerID);
        if (lastCall != null && lastCall + cooldownTicks > serverTicks) {
            return lastCall + cooldownTicks - serverTicks;
        }
        //Forget everyone who may call again, so this doesn't keep every player who's ever called.
        lastCalls.values().removeIf(time -> time + cooldownTicks <= serverTicks);
        lastCalls.put(playerID, serverTicks);
        return 0;
    }

    /**Refunds a player's cooldown if a call started on callTick was refused before it got going.**/
    static void refundCooldown(UUID playerID, long callTick) {
        Long recorded = lastCalls.get(playerID);
        if (recorded != null && recorded == callTick) {
            lastCalls.remove(playerID);
        }
    }

    /**Starts a call to the vehicle for the player, in place of any call it's already on.**/
    static void startCall(ISummonWorld world, UUID playerID, UUID vehicleID, String name) {
        startCall(world, playerID, vehicleID, name, ArrivalMode.NORMAL);
    }

    /**Starts a call to the vehicle for the player with the requested arrival mode, in place of any call it's already on.**/
    static void startCall(ISummonWorld world, UUID playerID, UUID vehicleID, String name, ArrivalMode requestedMode) {
        endCall(vehicleID, playerID);
        VehicleSummonJob job = new VehicleSummonJob(world, playerID, vehicleID, name, requestedMode);
        job.callTick = serverTicks;
        jobs.put(vehicleID, job);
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
        tickCalls(getSummonWorld(world), getSearchTimePerTick());
    }

    /**
     * Most time all calls together may spend searching for spots and routes each server tick, in nanoseconds, shared
     * between them in every world.  Only {@link #MIN_SEARCH_TIME} goes over it.  Set by the summonSearchTime config:
     * at its default of 10 ms, the 4 to 154 ms a ground vehicle's route takes to plan has it on its way within a second.
     */
    private static long getSearchTimePerTick() {
        return Math.max(MIN_SEARCH_TIME_PER_TICK, ConfigSystem.settings.general.summonSearchTime.value) * 1_000_000L;
    }

    /**Runs a tick of the world's calls, sharing out the search time each server tick has, in nanoseconds.**/
    static void tickCalls(ISummonWorld world, long searchTimePerTick) {
        //Every world ticks once a server tick, so seeing one again means a new server tick has started.
        if (!worldsTicked.add(world)) {
            worldsTicked.clear();
            worldsTicked.add(world);
            ++firstJob;
            ++serverTicks;
        }
        if (worldsTicked.size() == 1) {
            searchTimeLeft = searchTimePerTick;
        }

        //Share the search time left evenly between every searching call yet to tick this server tick, in this world
        //and the worlds still to come, so non-searching drives don't dilute it and the first world doesn't take it all.
        List<VehicleSummonJob> worldJobs = new ArrayList<>();
        int searchingLeft = 0;
        for (VehicleSummonJob job : jobs.values()) {
            if (job.world == world) {
                worldJobs.add(job);
                if (job.isSearching()) {
                    ++searchingLeft;
                }
            } else if (!worldsTicked.contains(job.world) && job.isSearching()) {
                ++searchingLeft;
            }
        }
        for (int i = 0; i < worldJobs.size(); ++i) {
            VehicleSummonJob job = worldJobs.get((firstJob + i) % worldJobs.size());
            boolean searching = job.isSearching();
            long startTime = System.nanoTime();
            boolean done;
            try {
                done = job.tick(searching ? getSearchTime(searchTimeLeft, searchingLeft) : 0);
            } catch (RuntimeException e) {
                //A bug in one call mustn't take the server tick down with it, or leave the vehicle driving with no one at the wheel.
                InterfaceManager.coreInterface.logError("Vehicle summon failed, stopping it: " + e);
                e.printStackTrace();
                job.fail();
                done = true;
            }
            if (searching) {
                searchTimeLeft -= System.nanoTime() - startTime;
                --searchingLeft;
            }
            if (done) {
                if (job.wasRefused()) {
                    refundCooldown(job.playerID, job.callTick);
                }
                jobs.remove(job.vehicleID, job);
            }
        }
    }

    /**The search time the next call gets: an even share of what's left between the calls left, but never under {@link #MIN_SEARCH_TIME}.**/
    static long getSearchTime(long timeLeft, int callsLeft) {
        return Math.max(MIN_SEARCH_TIME, timeLeft / Math.max(1, callsLeft));
    }

    /**True if the vehicle is on a call.**/
    static boolean isCalled(UUID vehicleID) {
        return jobs.containsKey(vehicleID);
    }

    /**The call the vehicle is on, or null, for tests.**/
    static VehicleSummonJob getJob(UUID vehicleID) {
        return jobs.get(vehicleID);
    }

    /**Called every vehicle tick, on both sides, just before the vehicle is moved.**/
    public static void onVehicleTick(EntityVehicleF_Physics vehicle) {
        if (!vehicle.world.isClient()) {
            //Check once a second, and on the first tick too, so a vehicle loaded in a state a call left it in is
            //parked or held before its own physics has a second to move it, like an aircraft dropping out of the sky.
            if (vehicle.ticksExisted % 20 == 0 || vehicle.ticksExisted == 1) {
                boolean hasJob = jobs.containsKey(VehiclePhone.getPhoneID(vehicle));
                if (vehicle.getOrCreateVariable(VehiclePhone.VAR_DRIVING).isActive && !hasJob) {
                    //Left driving by a call that no longer exists, like one cut off by the vehicle unloading.  Park it.
                    new WrapperSummonVehicle(vehicle).park();
                }
                if (GroundAutopilot.isActive(vehicle) && (!hasJob || VehiclePhone.hasPlayerRider(vehicle))) {
                    //Ground autopilot left on from a call that ended or a player got in.  Stop it cleanly.
                    GroundAutopilot.stop(vehicle);
                    if (!VehiclePhone.hasPlayerRider(vehicle)) {
                        new WrapperSummonVehicle(vehicle).park();
                    }
                }
                VehiclePhone.holdIfFlownBefore(vehicle);
                boolean held = vehicle.getOrCreateVariable(VehiclePhone.VAR_FLY_HELD).isActive;
                if (!held && FlightAutopilot.isActive(vehicle) && !hasJob) {
                    //Flight left on from a call that no longer exists, like one cut off by a restart.  Hold it where it is.
                    VehiclePhone.holdInAir(vehicle);
                } else if (held && VehiclePhone.hasPlayerRider(vehicle)) {
                    //A player has got into an aircraft a call left in the sky.  Give it back to them.
                    VehiclePhone.releaseHold(vehicle);
                }
            }
            VehiclePhone.tickArrivalCues(vehicle);
        }
        FlightAutopilot.apply(vehicle);
        GroundAutopilot.apply(vehicle);
    }

    /**
     * Called when a vehicle is removed from the world on either side, unloaded or not.  A call it's on notices by itself
     * on its next tick; this only drops what the ground autopilot kept of it on this side.
     */
    public static void onVehicleRemoved(EntityVehicleF_Physics vehicle) {
        GroundAutopilot.forget(vehicle);
    }

    /**
     * True if the vehicle is loaded in a server world other than this one, or was last saved in one.  Every server
     * world has been ticked, so is in {@link #summonWorlds}.  Loads no chunks there.
     */
    static boolean isInOtherWorld(AWrapperWorld world, UUID phoneID) {
        for (AWrapperWorld otherWorld : summonWorlds.keySet()) {
            if (otherWorld != world && (VehiclePhone.getLoadedVehicle(otherWorld, phoneID) != null || VehiclePhone.LOCATIONS.getLastPosition(otherWorld, phoneID) != null)) {
                return true;
            }
        }
        return false;
    }

    /**What jobs in the world see of it, made the first time it's asked for.**/
    private static WrapperSummonWorld getSummonWorld(AWrapperWorld world) {
        return summonWorlds.computeIfAbsent(world, WrapperSummonWorld::new);
    }

    /**Called when a server world unloads.  Leaves any vehicles on their way safe, and saves where vehicles are.**/
    public static void onWorldUnload(AWrapperWorld world) {
        ISummonWorld summonWorld = summonWorlds.remove(world);
        if (summonWorld != null) {
            endCalls(summonWorld);
        }
        VehiclePhone.LOCATIONS.onWorldUnload(world);
    }

    /**Ends every call in the world, leaving the vehicles safe, and forgets it.**/
    static void endCalls(ISummonWorld world) {
        Iterator<VehicleSummonJob> iterator = jobs.values().iterator();
        while (iterator.hasNext()) {
            VehicleSummonJob job = iterator.next();
            if (job.world == world) {
                job.cancel();
                iterator.remove();
            }
        }
        worldsTicked.remove(world);
    }
}
