package minecrafttransportsimulator.systems.summoning;

import java.util.List;
import java.util.UUID;

import minecrafttransportsimulator.baseclasses.ComputedVariable;
import minecrafttransportsimulator.baseclasses.Point3D;
import minecrafttransportsimulator.baseclasses.RotationMatrix;
import minecrafttransportsimulator.baseclasses.TowingConnection;
import minecrafttransportsimulator.entities.instances.APart;
import minecrafttransportsimulator.entities.instances.EntityVehicleF_Physics;
import minecrafttransportsimulator.entities.instances.PartEngine;
import minecrafttransportsimulator.items.instances.ItemVehicle;
import minecrafttransportsimulator.jsondefs.JSONPart.EngineType;
import minecrafttransportsimulator.mcinterface.AWrapperWorld;
import minecrafttransportsimulator.mcinterface.IWrapperNBT;
import minecrafttransportsimulator.mcinterface.InterfaceManager;
import minecrafttransportsimulator.systems.ConfigSystem;
import minecrafttransportsimulator.systems.navigation.FlightAutopilot;
import minecrafttransportsimulator.systems.navigation.GroundAutopilot;
import minecrafttransportsimulator.systems.navigation.Trailer;
import minecrafttransportsimulator.systems.navigation.VehicleDebugMarkers;
import minecrafttransportsimulator.systems.navigation.VehicleShape;
import minecrafttransportsimulator.systems.navigation.WrapperDrivenVehicle;

/**
 * A real MTS vehicle, as a {@link VehicleSummonJob} sees it.  Server only.
 *
 * @author HazedNapkin
 */
final class WrapperSummonVehicle extends WrapperDrivenVehicle implements ISummonVehicle {
    /**Most links of a towing chain followed, in case a bad save has one towing itself round in a loop.**/
    private static final int MAX_CHAIN = 16;

    WrapperSummonVehicle(EntityVehicleF_Physics vehicle) {
        super(vehicle);
    }

    /**
     * Also waits until it's hitched again to what it was towing or towed by when it was saved, which MTS gives up on
     * five seconds after it's loaded, so a call sees what it really tows.
     */
    @Override
    public boolean isSettled() {
        return vehicle.ticksExisted >= 2 && !vehicle.isLinkingSavedConnections();
    }

    @Override
    public boolean hasPlayerRider() {
        return VehiclePhone.hasPlayerRider(vehicle);
    }

    @Override
    public UUID getKeyID() {
        return vehicle.keyUUID;
    }

    @Override
    public boolean isAircraft() {
        return vehicle.definition.motorized.isAircraft;
    }

    @Override
    public boolean canFlyIn() {
        return VehiclePhone.canFlyIn(vehicle);
    }

    @Override
    public boolean isWrecked() {
        return vehicle.outOfHealth;
    }

    @Override
    public boolean hasWorkingEngine(boolean includeJets) {
        return !getWorkingEngines(includeJets).isEmpty();
    }

    /**Magic engines don't burn fuel, so a vehicle powered only by them never runs out.**/
    @Override
    public boolean isOutOfFuel(boolean includeJets) {
        if (vehicle.isCreative || ConfigSystem.settings.general.fuelUsageFactor.value == 0 || vehicle.fuelTank.getFluidLevel() != 0) {
            return false;
        }
        for (PartEngine engine : getWorkingEngines(includeJets)) {
            if (engine.definition.engine.type != EngineType.MAGIC) {
                return true;
            }
        }
        return false;
    }

    @Override
    public double getSummonDistance() {
        return vehicle.summonDistanceVar.currentValue;
    }

    @Override
    public double getSummonSpeed() {
        return vehicle.summonSpeedVar.currentValue;
    }

    @Override
    public double getArrivalAngle() {
        return vehicle.summonArrivalAngleVar.currentValue;
    }

    @Override
    public double getArrivalGap() {
        return vehicle.summonArrivalGapVar.currentValue;
    }

    @Override
    public ArrivalMode getDefaultArrivalMode() {
        return VehiclePhone.getDefaultArrivalMode(vehicle);
    }

    @Override
    public int getAllowedArrivalModesMask() {
        return VehiclePhone.getAllowedArrivalModesMask(vehicle);
    }

    @Override
    public double getSummonBraking() {
        return vehicle.summonBrakingVar.currentValue;
    }

    @Override
    public double getSummonTurnSpeed() {
        return vehicle.summonTurnSpeedVar.currentValue;
    }

    @Override
    public double getSummonSideAcceleration() {
        return vehicle.summonSideAccelerationVar.currentValue;
    }

    @Override
    public double getSummonApproachSideBias() {
        return vehicle.summonApproachSideBiasVar.currentValue;
    }

    @Override
    public double getSummonSkidSpeed() {
        return vehicle.summonSkidSpeedVar.currentValue;
    }

    @Override
    public double getSummonSkidAngle() {
        return vehicle.summonSkidAngleVar.currentValue;
    }

    @Override
    public double getSummonSkidBraking() {
        return vehicle.summonSkidBrakingVar.currentValue;
    }

    @Override
    public double getSummonSkidDistance() {
        return vehicle.summonSkidDistanceVar.currentValue;
    }

    @Override
    public double getSummonSkidRoll() {
        return vehicle.summonSkidRollVar.currentValue;
    }

    @Override
    public double getSummonSkidPitch() {
        return vehicle.summonSkidPitchVar.currentValue;
    }

    @Override
    public void startSkid(double targetX, double targetZ, double targetYaw, double entrySpeed, double skidDir, double skidAngle, double skidBraking, double skidRoll, double skidPitch) {
        GroundAutopilot.startSkid(vehicle, targetX, targetZ, targetYaw, entrySpeed, skidDir, skidAngle, skidBraking, skidRoll, skidPitch);
    }

    @Override
    public void startScriptedRoute(GroundAutopilot.ScriptedRoute route, double startAlong, double startSpeed) {
        GroundAutopilot.startScriptedRoute(vehicle, route, startAlong, startSpeed);
    }

    @Override
    public void syncScriptedRoute() {
        GroundAutopilot.syncScriptedRoute(vehicle);
    }

    @Override
    public void setScriptedPaused(boolean paused) {
        GroundAutopilot.setPaused(vehicle, paused);
    }

    @Override
    public void stopGroundAutopilot() {
        GroundAutopilot.stop(vehicle);
    }

    @Override
    public boolean isGroundAutopilotActive() {
        return GroundAutopilot.isActive(vehicle);
    }

    @Override
    public boolean isGroundAutopilotFinished() {
        return GroundAutopilot.isFinished(vehicle);
    }

    @Override
    public double getScriptedAlong() {
        return GroundAutopilot.getScriptedAlong(vehicle);
    }

    @Override
    public double getScriptedSpeed() {
        return GroundAutopilot.getScriptedSpeed(vehicle);
    }

    @Override
    public void triggerArrivalCues() {
        VehiclePhone.triggerArrivalCues(vehicle);
    }

    @Override
    public double[] getAlignPoint(double arrivalAngle) {
        return ArrivalPlanner.getAlignPoint(vehicle, arrivalAngle);
    }

    @Override
    public boolean isMarkedDriving() {
        return vehicle.getOrCreateVariable(VehiclePhone.VAR_DRIVING).isActive;
    }

    @Override
    public void beginDriving() {
        VehiclePhone.cancelArrivalCues(vehicle);
        ComputedVariable driving = vehicle.getOrCreateVariable(VehiclePhone.VAR_DRIVING);
        if (!driving.isActive) {
            vehicle.getOrCreateVariable(VehiclePhone.VAR_SIMPLE_THROTTLE_BEFORE).setActive(vehicle.isSimpleThrottleVar.isActive, false);
            driving.setActive(true, false);
        }
        if (!vehicle.isSimpleThrottleVar.isActive) {
            vehicle.isSimpleThrottleVar.setActive(true, true);
        }
    }

    @Override
    public void stopControls() {
        GroundAutopilot.stop(vehicle);
        ComputedVariable driving = vehicle.getOrCreateVariable(VehiclePhone.VAR_DRIVING);
        if (driving.isActive) {
            ComputedVariable simpleThrottleBefore = vehicle.getOrCreateVariable(VehiclePhone.VAR_SIMPLE_THROTTLE_BEFORE);
            if (vehicle.isSimpleThrottleVar.isActive != simpleThrottleBefore.isActive) {
                vehicle.isSimpleThrottleVar.setActive(simpleThrottleBefore.isActive, true);
            }
            simpleThrottleBefore.setActive(false, false);
            driving.setActive(false, false);
        }
        releaseControls();
    }

    @Override
    public void park() {
        stopControls();
        setParkingBrake(true);
    }

    /**
     * Clients only see vehicle movement through MTS's movement deltas, so just changing the position on the server
     * would leave them with the vehicle in the old place.  So it's saved and spawned again from the save instead.  It
     * keeps its phone ID, so the phone still knows it, and anything else it saves, like its engines running.
     * <p>
     * What it's towing is unhitched as a player would, so it's left parked and free, not hitched to a vehicle that's
     * gone, which would stop it ever ticking again.
     */
    @Override
    public Saved remove(Point3D position, double yaw, double speed) {
        for (int i = vehicle.towingConnections.size() - 1; i >= 0; --i) {
            vehicle.disconnectTrailer(i);
        }
        if (vehicle.towedByConnection != null) {
            EntityVehicleF_Physics towing = vehicle.towedByConnection.towingVehicle;
            int index = towing.towingConnections.indexOf(vehicle.towedByConnection);
            if (index >= 0) {
                towing.disconnectTrailer(index);
            }
        }
        vehicle.disconnectAllConnections();
        IWrapperNBT data = save(vehicle, position, yaw, speed);
        AWrapperWorld world = vehicle.world;
        ItemVehicle item = (ItemVehicle) vehicle.cachedItem;
        vehicle.remove();
        return () -> new WrapperSummonVehicle(spawn(world, item, data));
    }

    /**
     * Both are saved still hitched, as MTS saves them, and both are removed before either is spawned again, so each
     * keeps its uniqueUUID, and its parts theirs, which the saved hitch finds the other by.  Spawned, each hitches
     * itself to the other from its save once both have ticked a while, as when a chunk with both in loads, on the
     * server and on each client.  Hitching them here instead would need the clients to have both before being told.
     */
    @Override
    public Saved removeWithTrailer(Point3D position, double yaw, Point3D trailerPosition, double trailerYaw) {
        if (vehicle.towingConnections.size() != 1 || vehicle.towedByConnection != null) {
            return remove(position, yaw, 0);
        }
        EntityVehicleF_Physics trailer = vehicle.towingConnections.get(0).towedVehicle;
        //Held where it's put until it's hitched, which lets go of it again.
        trailer.parkingBrakeVar.setTo(1, false);
        IWrapperNBT data = save(vehicle, position, yaw, 0);
        IWrapperNBT trailerData = save(trailer, trailerPosition, trailerYaw, 0);
        AWrapperWorld world = vehicle.world;
        ItemVehicle item = (ItemVehicle) vehicle.cachedItem;
        ItemVehicle trailerItem = (ItemVehicle) trailer.cachedItem;
        vehicle.remove();
        trailer.remove();
        return () -> {
            EntityVehicleF_Physics spawned = spawn(world, item, data);
            spawn(world, trailerItem, trailerData);
            return new WrapperSummonVehicle(spawned);
        };
    }

    /**Saves the vehicle as it would be at the position, facing the yaw and moving forwards at the speed in m/s.**/
    private static IWrapperNBT save(EntityVehicleF_Physics vehicle, Point3D position, double yaw, double speed) {
        IWrapperNBT data = vehicle.save(InterfaceManager.coreInterface.getNewNBTWrapper());
        data.setPoint3d("position", position);
        data.setPoint3d("angles", new Point3D(0, yaw, 0));
        //Motion is per tick, before the speed factor MTS scales it by.
        double motion = speed / 20D / vehicle.speedFactor;
        data.setPoint3d("motion", new Point3D(Math.sin(Math.toRadians(yaw)) * motion, 0, Math.cos(Math.toRadians(yaw)) * motion));
        data.setPoint3d("serverDeltaM", new Point3D());
        data.setPoint3d("serverDeltaR", new Point3D());
        data.setDouble("serverDeltaP", 0);
        return data;
    }

    /**Spawns a vehicle from its save, and notes where it is for phones.**/
    private static EntityVehicleF_Physics spawn(AWrapperWorld world, ItemVehicle item, IWrapperNBT data) {
        EntityVehicleF_Physics spawned = new EntityVehicleF_Physics(world, null, item, data);
        spawned.addPartsPostAddition(null, data);
        world.spawnEntity(spawned);
        VehiclePhone.LOCATIONS.update(spawned, VehiclePhone.getPhoneID(spawned));
        return spawned;
    }

    @Override
    public boolean isTowed() {
        return vehicle.towedByConnection != null;
    }

    @Override
    public int getTowedCount() {
        return countTowed(vehicle, 0);
    }

    private static int countTowed(EntityVehicleF_Physics vehicle, int depth) {
        int count = 0;
        if (depth < MAX_CHAIN) {
            for (TowingConnection connection : vehicle.towingConnections) {
                count += 1 + countTowed(connection.towedVehicle, depth + 1);
            }
        }
        return count;
    }

    /**
     * The hitch and hookup are where MTS puts them each tick, taken into each vehicle's own space, so a hitch on a
     * part, or a vehicle tilted on a slope, comes out right.  A mounted or restricted hitch holds the trailer turned
     * with the vehicle, at the yaw it's at now.
     */
    @Override
    public Trailer getTrailer() {
        if (vehicle.towingConnections.size() != 1) {
            return null;
        }
        TowingConnection connection = vehicle.towingConnections.get(0);
        EntityVehicleF_Physics towed = connection.towedVehicle;
        if (!towed.towingConnections.isEmpty() || connection.hitchConnection == null || connection.hookupConnection == null) {
            return null;
        }
        Point3D hitch = getConnectionPoint(connection.hitchConnection.pos, connection.towingEntity.scale, connection.towingEntity.orientation, connection.towingEntity.position, vehicle);
        Point3D hookup = getConnectionPoint(connection.hookupConnection.pos, connection.towedEntity.scale, connection.towedEntity.orientation, connection.towedEntity.position, towed);
        boolean rigid = connection.hitchConnection.mounted || connection.hitchConnection.restricted;
        double rigidYaw = RotationMatrix.clampAngle(towed.orientation.angles.y - vehicle.orientation.angles.y);
        return new Trailer(VehicleShape.of(towed), hitch.x, hitch.z, hookup.x, hookup.z, rigid, rigidYaw);
    }

    /**Where a hitch or hookup at pos on an entity is, in the vehicle's own space.**/
    private static Point3D getConnectionPoint(Point3D pos, Point3D scale, RotationMatrix orientation, Point3D position, EntityVehicleF_Physics vehicle) {
        return pos.copy().multiply(scale).rotate(orientation).add(position).subtract(vehicle.position).reOrigin(vehicle.orientation);
    }

    @Override
    public String getTowedKind() {
        if (vehicle.towingConnections.isEmpty()) {
            return null;
        }
        EntityVehicleF_Physics towed = vehicle.towingConnections.get(0).towedVehicle;
        return towed.definition.packID + ":" + towed.definition.systemName;
    }

    @Override
    public UUID getTowedRiderID() {
        return getTowedRiderID(vehicle, 0);
    }

    @Override
    public void disconnectTowed() {
        for (int i = vehicle.towingConnections.size() - 1; i >= 0; --i) {
            vehicle.disconnectTrailer(i);
        }
    }

    private static UUID getTowedRiderID(EntityVehicleF_Physics vehicle, int depth) {
        if (depth < MAX_CHAIN) {
            for (TowingConnection connection : vehicle.towingConnections) {
                for (APart part : connection.towedVehicle.allParts) {
                    if (part.rider != null) {
                        return part.rider.getID();
                    }
                }
                UUID rider = getTowedRiderID(connection.towedVehicle, depth + 1);
                if (rider != null) {
                    return rider;
                }
            }
        }
        return null;
    }

    @Override
    public void flyTo(Point3D target, double speed) {
        FlightAutopilot.flyTo(vehicle, target, speed);
    }

    @Override
    public void turnTo(double yaw) {
        FlightAutopilot.turnTo(vehicle, yaw);
    }

    @Override
    public void stopFlight() {
        FlightAutopilot.stop(vehicle);
    }

    @Override
    public boolean isFlown() {
        return FlightAutopilot.isActive(vehicle);
    }

    @Override
    public void holdInAir() {
        VehiclePhone.holdInAir(vehicle);
    }

    @Override
    public void releaseHold() {
        VehiclePhone.releaseHold(vehicle);
    }

    @Override
    public void clearHold() {
        set(vehicle.getOrCreateVariable(VehiclePhone.VAR_FLY_HELD), 0);
    }

    @Override
    public void setGearUp(boolean up) {
        set(vehicle.getOrCreateVariable(VehiclePhone.VAR_GEAR), up ? 1 : 0);
    }

    @Override
    public boolean hasWheelsDown() {
        //Note MTS's isAnythingOnGround() is true when nothing is on the ground, so check the grounded set directly.
        return !vehicle.groundDeviceCollective.groundedGroundDevices.isEmpty();
    }

    @Override
    public List<String> describeShape(VehicleShape shape) {
        return SummonPlanReport.getShape(vehicle, shape);
    }

    @Override
    public List<String> describeShapeBoxes(VehicleShape shape) {
        return SummonPlanReport.getShapeBoxes(vehicle, shape);
    }

    @Override
    public void sendDebugMarkers(List<VehicleDebugMarkers.Marker> markers) {
        if (WrapperSummonWorld.isDebugOn()) {
            VehicleDebugMarkers.send(vehicle, markers);
        }
    }
}
