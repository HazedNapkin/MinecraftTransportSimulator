package minecrafttransportsimulator.systems.summoning;

import java.util.ArrayList;
import java.util.List;
import java.util.UUID;

import minecrafttransportsimulator.baseclasses.BoundingBox;
import minecrafttransportsimulator.baseclasses.Point3D;
import minecrafttransportsimulator.entities.instances.EntityVehicleF_Physics;
import minecrafttransportsimulator.mcinterface.AWrapperWorld;
import minecrafttransportsimulator.mcinterface.IWrapperEntity;
import minecrafttransportsimulator.mcinterface.IWrapperPlayer;
import minecrafttransportsimulator.mcinterface.InterfaceManager;
import minecrafttransportsimulator.systems.ConfigSystem;
import minecrafttransportsimulator.systems.navigation.ITerrainQuery;
import minecrafttransportsimulator.systems.navigation.WrapperDrivenVehicle;

/**
 * A real world, as a {@link VehicleSummonJob} sees it.  Server only.
 *
 * @author HazedNapkin
 */
final class WrapperSummonWorld implements ISummonWorld {
    final AWrapperWorld world;
    /**The last player looked up, kept so looking them up every tick doesn't make a new wrapper each time.**/
    private WrapperSummonPlayer lastPlayer;

    WrapperSummonWorld(AWrapperWorld world) {
        this.world = world;
    }

    @Override
    public ISummonPlayer getPlayer(UUID playerID) {
        Object entity = world.getExternalEntity(playerID);
        if (!(entity instanceof IWrapperPlayer)) {
            return null;
        }
        if (lastPlayer == null || lastPlayer.player != entity) {
            lastPlayer = new WrapperSummonPlayer((IWrapperPlayer) entity);
        }
        return lastPlayer;
    }

    @Override
    public List<Point3D> getPlayersWithin(Point3D min, Point3D max) {
        List<Point3D> positions = new ArrayList<>();
        for (IWrapperPlayer player : world.getPlayersWithin(new BoundingBox(min, max))) {
            positions.add(player.getPosition());
        }
        return positions;
    }

    @Override
    public void getObstaclesWithin(Point3D min, Point3D max, UUID callerID, ISummonVehicle driven, List<double[]> obstacles) {
        obstacles.clear();
        BoundingBox box = new BoundingBox(min, max);
        for (IWrapperEntity entity : world.getEntitiesWithin(box)) {
            if (entity.isValid() && !callerID.equals(entity.getID())) {
                obstacles.add(getCorners(entity.getBounds()));
            }
        }
        //MTS vehicles aren't the world's own entities, so look through them as MTS does.
        EntityVehicleF_Physics drivenVehicle = driven instanceof WrapperDrivenVehicle ? ((WrapperDrivenVehicle) driven).vehicle : null;
        for (EntityVehicleF_Physics vehicle : world.getEntitiesOfType(EntityVehicleF_Physics.class)) {
            if (vehicle.isValid && vehicle != drivenVehicle && !isTowedBy(vehicle, drivenVehicle) && vehicle.encompassingBox.intersects(box)) {
                obstacles.add(getCorners(vehicle.encompassingBox));
            }
        }
    }

    /**The box's corners, as {minX, minY, minZ, maxX, maxY, maxZ}.**/
    private static double[] getCorners(BoundingBox box) {
        Point3D center = box.globalCenter;
        return new double[] { center.x - box.widthRadius, center.y - box.heightRadius, center.z - box.depthRadius, center.x + box.widthRadius, center.y + box.heightRadius, center.z + box.depthRadius };
    }

    /**True if the vehicle is being towed by the other, directly or along a chain of trailers.**/
    private static boolean isTowedBy(EntityVehicleF_Physics vehicle, EntityVehicleF_Physics other) {
        for (int i = 0; vehicle.towedByConnection != null && i < 16; ++i) {
            if (vehicle.towedByConnection.towingVehicle == other) {
                return true;
            }
            vehicle = vehicle.towedByConnection.towingVehicle;
        }
        return false;
    }

    @Override
    public ISummonVehicle getLoadedVehicle(UUID phoneID) {
        EntityVehicleF_Physics vehicle = VehiclePhone.getLoadedVehicle(world, phoneID);
        return vehicle != null ? new WrapperSummonVehicle(vehicle) : null;
    }

    @Override
    public Point3D getLastPosition(UUID phoneID) {
        return VehiclePhone.LOCATIONS.getLastPosition(world, phoneID);
    }

    @Override
    public boolean isInOtherWorld(UUID phoneID) {
        return VehicleSummonManager.isInOtherWorld(world, phoneID);
    }

    @Override
    public void forgetPosition(UUID phoneID) {
        VehiclePhone.LOCATIONS.forget(world, phoneID);
    }

    @Override
    public long getTime() {
        return world.getTime();
    }

    @Override
    public void keepChunkLoaded(Point3D position) {
        world.keepChunkLoaded(position);
    }

    @Override
    public ITerrainQuery getTerrain() {
        return ITerrainQuery.of(world);
    }

    @Override
    public long getMaxHeight() {
        return world.getMaxHeight();
    }

    @Override
    public double getMaxCallDistance() {
        return ConfigSystem.settings.general.summonMaxDistance.value;
    }

    @Override
    public boolean isDebugEnabled() {
        return isDebugOn();
    }

    /**True if the summonDebug config is on, which is what decides whether calls show their plans.**/
    static boolean isDebugOn() {
        return ConfigSystem.settings.general.summonDebug.value;
    }

    @Override
    public void logError(String message) {
        InterfaceManager.coreInterface.logError(message);
    }
}
