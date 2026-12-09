package minecrafttransportsimulator.systems.summoning;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.UUID;

import minecrafttransportsimulator.baseclasses.ComputedVariable;
import minecrafttransportsimulator.baseclasses.EntityInteractResult;
import minecrafttransportsimulator.baseclasses.Point3D;
import minecrafttransportsimulator.entities.instances.APart;
import minecrafttransportsimulator.entities.instances.EntityVehicleF_Physics;
import minecrafttransportsimulator.items.components.AItemBase;
import minecrafttransportsimulator.items.instances.ItemItem;
import minecrafttransportsimulator.mcinterface.AWrapperWorld;
import minecrafttransportsimulator.jsondefs.JSONItem.ItemComponentType;
import minecrafttransportsimulator.mcinterface.IWrapperItemStack;
import minecrafttransportsimulator.mcinterface.IWrapperNBT;
import minecrafttransportsimulator.mcinterface.IWrapperPlayer;
import minecrafttransportsimulator.mcinterface.InterfaceManager;
import minecrafttransportsimulator.packets.instances.PacketPlayerChatMessage;
import minecrafttransportsimulator.systems.LanguageSystem;
import minecrafttransportsimulator.systems.LanguageSystem.LanguageEntry;
import minecrafttransportsimulator.systems.navigation.FlightAutopilot;
import minecrafttransportsimulator.systems.navigation.VehicleLocationTracker;

/**
 * Helpers for vehicle phone items.  Vehicles are registered on a phone by sneak-clicking them,
 * and are stored on the phone's stack, so whoever holds the phone can call them.
 *
 * @author HazedNapkin
 */
public final class VehiclePhone {
    /**MTS's landing gear variable: 1 raises the gear, 0 lowers it.**/
    static final String VAR_GEAR = "gear_setpoint";
    /**
     * Set on an aircraft a call has left in the sky, which the summon flight holds in place until a player gets in.
     * Saved with the vehicle, so the hold carries over a restart.
     */
    static final String VAR_FLY_HELD = "phone_fly_held";
    /**
     * What {@link FlightAutopilot}'s flag was called when it was only for calls, which vehicles saved before then still
     * have.  Read by {@link #holdIfFlownBefore}, which can go once vehicles saved that long ago are rare.
     */
    private static final String VAR_FLY_BEFORE_AUTOPILOT = "phone_fly";
    /**
     * Set on a ground vehicle while a call is driving it, so if the call goes without letting go of the controls, as
     * when the vehicle unloads mid-drive or the server stops, it's parked once it's loaded again.  Saved with the
     * vehicle, along with whether its simple throttle was on before the call, to put back.  Server only.
     */
    static final String VAR_DRIVING = "phone_drive";
    static final String VAR_SIMPLE_THROTTLE_BEFORE = "phone_drive_simplethrottle";
    /**Arrival cue countdown variables ticked on the server in {@link VehicleSummonManager#onVehicleTick}.**/
    private static final String VAR_CUE_BRAKE = "phone_cue_brake";
    private static final String VAR_CUE_HORN = "phone_cue_horn";
    private static final String VAR_CUE_FLASH = "phone_cue_flash";
    private static final String VAR_CUE_FLASH_BEFORE = "phone_cue_flash_before";
    private static final double DEFAULT_BRAKE_HOLD_SECONDS = 0.4;
    private static final int HORN_CHIRP_TICKS = 5;
    private static final int HEADLIGHT_FLASH_TICKS = 10;
    static final int MAX_VEHICLES = 8;
    /**Top speed the summon flight uses to hold an aircraft in place, in blocks per tick.**/
    private static final double HOLD_SPEED = 0.2;
    /**Same reach as the clicks that {@link minecrafttransportsimulator.systems.ControlSystem} sends to entities.**/
    private static final double CLICK_DISTANCE = 3.5;
    private static final String DATA_VEHICLES = "phoneVehicles";
    private static final String DATA_VEHICLE_MODES = "phoneVehicleModes";
    /**Saved with the vehicle, and on its item when picked up, so placing it again keeps the ID phones know it by.**/
    public static final String PHONE_UUID_TAG = "phoneUUID";
    private static final String ENTRY_SEPARATOR = ";";
    /**Where vehicles were last saved, by phone ID, so calls can find vehicles whose chunks aren't loaded.  The file name is the one saves have always used.**/
    static final VehicleLocationTracker LOCATIONS = new VehicleLocationTracker("mtsvehiclelocations.txt");

    private VehiclePhone() {
    }

    public static boolean isPhone(AItemBase item) {
        return item instanceof ItemItem && ((ItemItem) item).definition.item.type == ItemComponentType.PHONE;
    }

    /**Registers the vehicle on the phone the player is holding.  Server only.**/
    public static void registerVehicle(EntityVehicleF_Physics vehicle, IWrapperPlayer player) {
        if (!canControl(player, vehicle)) {
            message(player, LanguageSystem.INTERACT_PHONE_NEEDKEY);
            return;
        }
        IWrapperItemStack stack = player.getHeldStack();
        List<PhoneEntry> entries = getEntries(stack);
        String name = getName(vehicle);
        UUID phoneID = getPhoneID(vehicle);
        entries.removeIf(entry -> entry.vehicleID.equals(phoneID));
        if (entries.size() >= MAX_VEHICLES) {
            message(player, LanguageSystem.INTERACT_PHONE_FULL);
            return;
        }
        if (vehicle.phoneUUID == null) {
            //Keep the ID it's had so far, so phones it was registered on before still know it.
            //It only reaches clients when they next load the vehicle, but until then they fall back to the same ID.
            vehicle.phoneUUID = phoneID;
        }
        ArrivalMode defaultMode = getDefaultArrivalMode(vehicle);
        int allowedMask = getAllowedArrivalModesMask(vehicle);
        entries.add(new PhoneEntry(phoneID, name, defaultMode, allowedMask));
        setEntries(stack, entries);
        LOCATIONS.update(vehicle, phoneID);
        message(player, LanguageSystem.INTERACT_PHONE_REGISTERED, name);
    }

    /**Called whenever a vehicle is saved, like when its chunk unloads, so calls know where it was left.**/
    public static void onVehicleSave(EntityVehicleF_Physics vehicle) {
        LOCATIONS.update(vehicle, getPhoneID(vehicle));
    }

    /**Called when a vehicle is removed from the world for good, like being picked up, so calls stop looking for it.**/
    public static void onVehiclePacked(EntityVehicleF_Physics vehicle) {
        LOCATIONS.forget(vehicle.world, getPhoneID(vehicle));
    }

    /**
     * The ID phones know this vehicle by.  Vehicles registered before phone IDs were saved, or never
     * registered at all, go by their {@link EntityVehicleF_Physics#uniqueUUID} until they're registered.
     */
    public static UUID getPhoneID(EntityVehicleF_Physics vehicle) {
        return vehicle.phoneUUID != null ? vehicle.phoneUUID : vehicle.uniqueUUID;
    }

    /**The loaded vehicle phones know by this ID, or null if it isn't loaded.  Works on both sides.**/
    public static EntityVehicleF_Physics getLoadedVehicle(AWrapperWorld world, UUID phoneID) {
        Object entity = world.getEntity(phoneID);
        if (entity instanceof EntityVehicleF_Physics && getPhoneID((EntityVehicleF_Physics) entity).equals(phoneID)) {
            return (EntityVehicleF_Physics) entity;
        }
        //Vehicles that have been picked up and placed again have a new uniqueUUID, so look through them all.
        for (EntityVehicleF_Physics vehicle : world.getEntitiesOfType(EntityVehicleF_Physics.class)) {
            if (phoneID.equals(vehicle.phoneUUID) && vehicle.isValid) {
                return vehicle;
            }
        }
        return null;
    }

    /**
     * True if the player may register and call this vehicle: it has no key, or they're
     * carrying its key.  Operators get no exception, as isOP() is true for every player in
     * singleplayer and LAN worlds.
     */
    static boolean canControl(IWrapperPlayer player, EntityVehicleF_Physics vehicle) {
        return vehicle.keyUUID == null || hasKey(player, vehicle.keyUUID);
    }

    /**True if the player is carrying the key with the ID.**/
    static boolean hasKey(IWrapperPlayer player, UUID keyID) {
        for (int i = 0; i < player.getInventory().getSize(); ++i) {
            IWrapperNBT data = player.getInventory().getStack(i).getData();
            if (data != null && keyID.equals(data.getUUID(ItemItem.KEY_UUID_TAG))) {
                return true;
            }
        }
        return false;
    }

    /**
     * True if the player is aiming at a vehicle or one of its parts.  Clicks on those go to
     * {@link ItemItem#doEntityInteraction}, so the phone screen shouldn't also open.  This is checked
     * server-side because 1.12.2 sends vanilla's item use to the server before it can be cancelled on the client.
     */
    public static boolean isAimingAtVehicle(IWrapperPlayer player) {
        Point3D startPosition = player.getEyePosition();
        Point3D endPosition = player.getLineOfSight(CLICK_DISTANCE).add(startPosition);
        EntityInteractResult result = player.getWorld().getMultipartEntityIntersect(startPosition, endPosition);
        return result != null && (result.entity instanceof EntityVehicleF_Physics || (result.entity instanceof APart && ((APart) result.entity).vehicleOn != null));
    }

    /**
     * True if this aircraft flies itself over to the player when called, rather than being placed on the ground:
     * its motorized summonFlyIn is set, or a variable modifier has turned it on.
     */
    static boolean canFlyIn(EntityVehicleF_Physics vehicle) {
        return vehicle.summonFlyInVar.isActive;
    }

    /**The vehicle's default arrival mode from its JSON definition (defaults to {@link ArrivalMode#NORMAL}).**/
    public static ArrivalMode getDefaultArrivalMode(EntityVehicleF_Physics vehicle) {
        return ArrivalMode.fromId(vehicle.definition.motorized.summonArrivalMode);
    }

    /**Bitmask of arrival modes enabled for this vehicle in its JSON definition (defaults to normal only).**/
    public static int getAllowedArrivalModesMask(EntityVehicleF_Physics vehicle) {
        return ArrivalMode.maskFromDefinition(vehicle.definition.motorized.summonArrivalMode, vehicle.definition.motorized.summonArrivalModes);
    }

    /**Triggers brief arrival cues (brake-light hold, optional horn chirp and headlight flash).  Server only.**/
    static void triggerArrivalCues(EntityVehicleF_Physics vehicle) {
        double brakeHoldSeconds = vehicle.summonArrivalBrakeHoldVar.currentValue;
        if (brakeHoldSeconds >= 0) {
            int brakeTicks = (int) Math.round((brakeHoldSeconds > 0 ? brakeHoldSeconds : DEFAULT_BRAKE_HOLD_SECONDS) * 20.0);
            if (brakeTicks > 0) {
                vehicle.brakeVar.setTo(1, true);
                vehicle.getOrCreateVariable(VAR_CUE_BRAKE).setTo(brakeTicks, false);
            }
        }
        if (vehicle.summonArrivalHornVar.isActive) {
            vehicle.hornVar.setTo(1, true);
            vehicle.getOrCreateVariable(VAR_CUE_HORN).setTo(HORN_CHIRP_TICKS, false);
        }
        if (vehicle.summonArrivalFlashVar.isActive) {
            ComputedVariable flashVar = vehicle.getOrCreateVariable(VAR_CUE_FLASH);
            if (flashVar.currentValue <= 0) {
                vehicle.getOrCreateVariable(VAR_CUE_FLASH_BEFORE).setActive(vehicle.headLightVar.isActive, false);
            }
            vehicle.headLightVar.setTo(1, true);
            flashVar.setTo(HEADLIGHT_FLASH_TICKS, false);
        }
    }

    /**Advances and finishes any active arrival cues on the vehicle.  Server only.**/
    static void tickArrivalCues(EntityVehicleF_Physics vehicle) {
        ComputedVariable brakeCue = vehicle.getOrCreateVariable(VAR_CUE_BRAKE);
        ComputedVariable hornCue = vehicle.getOrCreateVariable(VAR_CUE_HORN);
        ComputedVariable flashCue = vehicle.getOrCreateVariable(VAR_CUE_FLASH);
        if (brakeCue.currentValue <= 0 && hornCue.currentValue <= 0 && flashCue.currentValue <= 0) {
            return;
        }
        if (hasPlayerRider(vehicle)) {
            cancelArrivalCues(vehicle);
            return;
        }
        if (brakeCue.currentValue > 0) {
            double left = brakeCue.currentValue - 1;
            brakeCue.setTo(Math.max(0, left), false);
            if (left <= 0) {
                vehicle.brakeVar.setTo(0, true);
            }
        }
        if (hornCue.currentValue > 0) {
            double left = hornCue.currentValue - 1;
            hornCue.setTo(Math.max(0, left), false);
            if (left <= 0) {
                vehicle.hornVar.setTo(0, true);
            }
        }
        if (flashCue.currentValue > 0) {
            double left = flashCue.currentValue - 1;
            flashCue.setTo(Math.max(0, left), false);
            if (left <= 0) {
                boolean before = vehicle.getOrCreateVariable(VAR_CUE_FLASH_BEFORE).isActive;
                vehicle.headLightVar.setActive(before, true);
                vehicle.getOrCreateVariable(VAR_CUE_FLASH_BEFORE).setActive(false, false);
            }
        }
    }

    /**Cancels any in-progress arrival cues immediately and restores previous headlight/horn/brake states.  Server only.**/
    static void cancelArrivalCues(EntityVehicleF_Physics vehicle) {
        ComputedVariable brakeCue = vehicle.getOrCreateVariable(VAR_CUE_BRAKE);
        if (brakeCue.currentValue > 0) {
            brakeCue.setTo(0, false);
            vehicle.brakeVar.setTo(0, true);
        }
        ComputedVariable hornCue = vehicle.getOrCreateVariable(VAR_CUE_HORN);
        if (hornCue.currentValue > 0) {
            hornCue.setTo(0, false);
            vehicle.hornVar.setTo(0, true);
        }
        ComputedVariable flashCue = vehicle.getOrCreateVariable(VAR_CUE_FLASH);
        if (flashCue.currentValue > 0) {
            flashCue.setTo(0, false);
            boolean before = vehicle.getOrCreateVariable(VAR_CUE_FLASH_BEFORE).isActive;
            vehicle.headLightVar.setActive(before, true);
            vehicle.getOrCreateVariable(VAR_CUE_FLASH_BEFORE).setActive(false, false);
        }
    }

    /**
     * Leaves the aircraft in the sky where it is until a player gets in.  The summon flight holds it in place, as
     * otherwise it'd be left to its own flight physics and could fall.  Server only.
     */
    static void holdInAir(EntityVehicleF_Physics vehicle) {
        FlightAutopilot.flyTo(vehicle, vehicle.position.copy(), HOLD_SPEED);
        setIfChanged(vehicle, VAR_FLY_HELD, 1);
    }

    /**
     * Gives an aircraft a call left in the sky to the player who's got in: stops the summon flight, so it's back to
     * its own flight physics, set up as it was before the call.  Server only.
     */
    static void releaseHold(EntityVehicleF_Physics vehicle) {
        FlightAutopilot.stop(vehicle);
        setIfChanged(vehicle, VAR_FLY_HELD, 0);
    }

    /**
     * Holds an aircraft in the sky that was saved being flown by a call before flying moved to {@link FlightAutopilot},
     * under the old name, which nothing flies any more, so it isn't left to fall.  Server only.
     */
    static void holdIfFlownBefore(EntityVehicleF_Physics vehicle) {
        ComputedVariable flown = vehicle.getOrCreateVariable(VAR_FLY_BEFORE_AUTOPILOT);
        if (flown.isActive) {
            flown.setTo(0, true);
            holdInAir(vehicle);
        }
    }

    /**True if a player is riding anywhere in the vehicle.**/
    static boolean hasPlayerRider(EntityVehicleF_Physics vehicle) {
        for (APart part : vehicle.allParts) {
            if (part.rider instanceof IWrapperPlayer) {
                return true;
            }
        }
        return false;
    }

    /**Sets the variable and syncs it to clients, only if it's changed.**/
    private static void setIfChanged(EntityVehicleF_Physics vehicle, String variableName, double value) {
        ComputedVariable variable = vehicle.getOrCreateVariable(variableName);
        if (variable.currentValue != value) {
            variable.setTo(value, true);
        }
    }

    static String getName(EntityVehicleF_Physics vehicle) {
        return vehicle.subDefinition.name != null ? vehicle.subDefinition.name : vehicle.definition.general.name;
    }

    public static List<PhoneEntry> getEntries(IWrapperItemStack stack) {
        List<PhoneEntry> entries = new ArrayList<>();
        IWrapperNBT data = stack.getData();
        if (data != null) {
            Map<UUID, ArrivalMode> modes = new HashMap<>();
            Map<UUID, Integer> masks = new HashMap<>();
            for (String modeValue : data.getStrings(DATA_VEHICLE_MODES)) {
                String[] parts = modeValue.split(ENTRY_SEPARATOR);
                if (parts.length >= 3) {
                    try {
                        UUID id = UUID.fromString(parts[0]);
                        ArrivalMode mode = ArrivalMode.fromId(parts[1]);
                        int mask = ArrivalMode.sanitizeMask(Integer.parseInt(parts[2]));
                        modes.put(id, mode.resolveAllowed(mask, ArrivalMode.NORMAL));
                        masks.put(id, mask);
                    } catch (IllegalArgumentException e) {
                        //Corrupt mode entry, fall back to defaults.
                    }
                }
            }
            for (String value : data.getStrings(DATA_VEHICLES)) {
                int split = value.indexOf(ENTRY_SEPARATOR);
                if (split > 0) {
                    try {
                        UUID id = UUID.fromString(value.substring(0, split));
                        int mask = masks.containsKey(id) ? masks.get(id) : ArrivalMode.DEFAULT_MASK;
                        ArrivalMode mode = modes.containsKey(id) ? modes.get(id) : ArrivalMode.NORMAL;
                        entries.add(new PhoneEntry(id, value.substring(split + 1), mode.resolveAllowed(mask, ArrivalMode.NORMAL), mask));
                    } catch (IllegalArgumentException e) {
                        //Corrupt entry, drop it.
                    }
                }
            }
        }
        return entries;
    }

    static void setEntries(IWrapperItemStack stack, List<PhoneEntry> entries) {
        IWrapperNBT data = stack.getData();
        if (data == null) {
            data = InterfaceManager.coreInterface.getNewNBTWrapper();
        }
        List<String> values = new ArrayList<>();
        List<String> modeValues = new ArrayList<>();
        for (PhoneEntry entry : entries) {
            values.add(entry.vehicleID + ENTRY_SEPARATOR + entry.name);
            modeValues.add(entry.vehicleID + ENTRY_SEPARATOR + entry.mode.id + ENTRY_SEPARATOR + entry.allowedModesMask);
        }
        data.setStrings(DATA_VEHICLES, values);
        data.setStrings(DATA_VEHICLE_MODES, modeValues);
        stack.setData(data);
    }

    static void message(IWrapperPlayer player, LanguageEntry language, Object... args) {
        if (player != null) {
            player.sendPacket(new PacketPlayerChatMessage(player, language, args));
        }
    }

    /**A vehicle registered on a phone.**/
    public static final class PhoneEntry {
        public final UUID vehicleID;
        public final String name;
        public ArrivalMode mode;
        public int allowedModesMask;

        PhoneEntry(UUID vehicleID, String name) {
            this(vehicleID, name, ArrivalMode.NORMAL, ArrivalMode.DEFAULT_MASK);
        }

        PhoneEntry(UUID vehicleID, String name, ArrivalMode mode, int allowedModesMask) {
            this.vehicleID = vehicleID;
            this.name = name;
            this.allowedModesMask = ArrivalMode.sanitizeMask(allowedModesMask);
            this.mode = (mode != null ? mode : ArrivalMode.NORMAL).resolveAllowed(this.allowedModesMask, ArrivalMode.NORMAL);
        }
    }
}
