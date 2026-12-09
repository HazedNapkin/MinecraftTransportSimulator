package minecrafttransportsimulator.systems.summoning;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.HashSet;
import java.util.List;
import java.util.Map;
import java.util.Set;
import java.util.UUID;

import minecrafttransportsimulator.baseclasses.Point3D;
import minecrafttransportsimulator.systems.navigation.CountingTerrain;
import minecrafttransportsimulator.systems.navigation.FakeTerrain;
import minecrafttransportsimulator.systems.navigation.ITerrainQuery;

/**
 * A made-up world for testing {@link VehicleSummonJob}, of {@link FakeTerrain} blocks, {@link FakeSummonPlayer}s and
 * {@link FakeSummonVehicle}s.  A vehicle can be put in unloaded, at a last known position: it loads once the job keeps
 * its chunk loaded.  {@link #tick()} runs a server tick after the job's: time moves on and every vehicle moves.
 * <p>
 * It counts what a test needs to check nothing was lost or duplicated: how many of each vehicle are in the world, and
 * how many times one was teleported.
 *
 * @author HazedNapkin
 */
final class FakeSummonWorld implements ISummonWorld {
    final FakeTerrain terrain;
    /**Counts every question asked of the terrain.**/
    final CountingTerrain counter;
    final Map<UUID, FakeSummonPlayer> players = new HashMap<>();
    /**Every vehicle in the world, loaded or not.**/
    final List<FakeSummonVehicle> vehicles = new ArrayList<>();
    private final Map<UUID, Point3D> lastPositions = new HashMap<>();
    /**Vehicles that aren't loaded, by where they are.**/
    private final Map<UUID, FakeSummonVehicle> unloaded = new HashMap<>();
    final List<String> errors = new ArrayList<>();
    long time;
    int teleports;
    /**Vehicles in another world, by phone ID.**/
    final Set<UUID> inOtherWorld = new HashSet<>();
    /**Furthest a vehicle may be called from, in blocks, or 0 for no limit.**/
    double maxCallDistance;
    /**
     * Other things in the world a driven vehicle should give way to, like animals, as {minX, minY, minZ, maxX, maxY,
     * maxZ}: move one by changing its numbers.  Players other than the caller count too.
     */
    final List<double[]> things = new ArrayList<>();
    /**How many times the job has asked what's in its way.**/
    int obstacleQueries;
    /**Every trailer in the world, and how many times one was teleported with the vehicle towing it.**/
    final List<FakeSummonVehicle.FakeTrailer> trailers = new ArrayList<>();
    int trailerTeleports;
    /**Set to have trailers teleported with a vehicle never hitch to it again.**/
    boolean hitchFails;
    /**What's spawned this tick, which only moves from next tick, as an entity spawned during the world tick does.**/
    private final List<FakeSummonVehicle> justSpawned = new ArrayList<>();

    FakeSummonWorld(FakeTerrain terrain) {
        this.terrain = terrain;
        this.counter = new CountingTerrain(terrain);
    }

    FakeSummonPlayer addPlayer(double x, double y, double z) {
        FakeSummonPlayer player = new FakeSummonPlayer(x, y, z);
        players.put(player.id, player);
        return player;
    }

    /**Puts a vehicle of the type on the ground at the position, loaded and settled in.**/
    FakeSummonVehicle addVehicle(SummonScenarios.Vehicle type, double x, double z, double yaw) {
        FakeSummonVehicle vehicle = new FakeSummonVehicle(this, UUID.randomUUID(), type, x, type.shape.groundOffset(), z, yaw, 0);
        vehicle.ticksExisted = 100;
        vehicle.setParkingBrake(true);
        vehicles.add(vehicle);
        lastPositions.put(vehicle.phoneID, vehicle.getPosition().copy());
        return vehicle;
    }

    /**Puts a vehicle of the type on the ground at the position, but not loaded, so the job has to load its chunk.**/
    FakeSummonVehicle addUnloadedVehicle(SummonScenarios.Vehicle type, double x, double z, double yaw) {
        FakeSummonVehicle vehicle = addVehicle(type, x, z, yaw);
        vehicle.ticksExisted = 0;
        unloaded.put(vehicle.phoneID, vehicle);
        return vehicle;
    }

    /**Runs the rest of a server tick: time moves on, and every loaded vehicle moves.**/
    void tick() {
        ++time;
        for (FakeSummonVehicle vehicle : vehicles) {
            if (vehicle.valid && !unloaded.containsKey(vehicle.phoneID) && !justSpawned.contains(vehicle)) {
                vehicle.step();
            }
        }
        justSpawned.clear();
    }

    /**How many of the vehicle with the phone ID are in the world, loaded or not.**/
    int count(UUID phoneID) {
        int count = 0;
        for (FakeSummonVehicle vehicle : vehicles) {
            if (vehicle.valid && vehicle.phoneID.equals(phoneID)) {
                ++count;
            }
        }
        return count;
    }

    /**How many trailers are in the world.**/
    int countTrailers() {
        int count = 0;
        for (FakeSummonVehicle.FakeTrailer trailer : trailers) {
            if (trailer.valid) {
                ++count;
            }
        }
        return count;
    }

    /**The trailer in the world, if there's one, or null.**/
    FakeSummonVehicle.FakeTrailer getTrailer() {
        for (FakeSummonVehicle.FakeTrailer trailer : trailers) {
            if (trailer.valid) {
                return trailer;
            }
        }
        return null;
    }

    /**The vehicle with the phone ID in the world, or null if there isn't one.**/
    FakeSummonVehicle get(UUID phoneID) {
        for (FakeSummonVehicle vehicle : vehicles) {
            if (vehicle.valid && vehicle.phoneID.equals(phoneID)) {
                return vehicle;
            }
        }
        return null;
    }

    void removed(FakeSummonVehicle vehicle) {
        ++teleports;
    }

    void spawned(FakeSummonVehicle vehicle) {
        vehicles.add(vehicle);
        justSpawned.add(vehicle);
        lastPositions.put(vehicle.phoneID, vehicle.getPosition().copy());
    }

    @Override
    public ISummonPlayer getPlayer(UUID playerID) {
        return players.get(playerID);
    }

    @Override
    public List<Point3D> getPlayersWithin(Point3D min, Point3D max) {
        List<Point3D> positions = new ArrayList<>();
        for (FakeSummonPlayer player : players.values()) {
            Point3D position = player.position;
            if (position.x >= min.x && position.x <= max.x && position.y >= min.y && position.y <= max.y && position.z >= min.z && position.z <= max.z) {
                positions.add(position);
            }
        }
        return positions;
    }

    @Override
    public void getObstaclesWithin(Point3D min, Point3D max, UUID callerID, ISummonVehicle driven, List<double[]> obstacles) {
        ++obstacleQueries;
        obstacles.clear();
        for (double[] thing : things) {
            if (thing[0] < max.x && thing[3] > min.x && thing[1] < max.y && thing[4] > min.y && thing[2] < max.z && thing[5] > min.z) {
                obstacles.add(thing.clone());
            }
        }
        for (FakeSummonPlayer player : players.values()) {
            Point3D position = player.position;
            if (!player.id.equals(callerID) && position.x + 0.3 > min.x && position.x - 0.3 < max.x && position.y + 1.8 > min.y && position.y < max.y && position.z + 0.3 > min.z && position.z - 0.3 < max.z) {
                obstacles.add(new double[] { position.x - 0.3, position.y, position.z - 0.3, position.x + 0.3, position.y + 1.8, position.z + 0.3 });
            }
        }
    }

    @Override
    public ISummonVehicle getLoadedVehicle(UUID phoneID) {
        if (unloaded.containsKey(phoneID)) {
            return null;
        }
        return get(phoneID);
    }

    @Override
    public Point3D getLastPosition(UUID phoneID) {
        return lastPositions.get(phoneID);
    }

    @Override
    public boolean isInOtherWorld(UUID phoneID) {
        return inOtherWorld.contains(phoneID);
    }

    @Override
    public void forgetPosition(UUID phoneID) {
        lastPositions.remove(phoneID);
    }

    @Override
    public long getTime() {
        return time;
    }

    @Override
    public void keepChunkLoaded(Point3D position) {
        //Loads any vehicle in the same chunk.
        int chunkX = (int) Math.floor(position.x) >> 4;
        int chunkZ = (int) Math.floor(position.z) >> 4;
        unloaded.values().removeIf(vehicle -> ((int) Math.floor(vehicle.getPosition().x) >> 4) == chunkX && ((int) Math.floor(vehicle.getPosition().z) >> 4) == chunkZ);
    }

    @Override
    public ITerrainQuery getTerrain() {
        return counter;
    }

    @Override
    public long getMaxHeight() {
        return FakeTerrain.MAX_Y + 1;
    }

    @Override
    public double getMaxCallDistance() {
        return maxCallDistance;
    }

    @Override
    public boolean isDebugEnabled() {
        return false;
    }

    @Override
    public void logError(String message) {
        errors.add(message);
    }
}
