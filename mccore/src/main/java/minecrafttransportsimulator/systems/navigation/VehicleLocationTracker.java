package minecrafttransportsimulator.systems.navigation;

import java.io.BufferedReader;
import java.io.BufferedWriter;
import java.io.File;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.StandardCopyOption;
import java.util.HashMap;
import java.util.Map;
import java.util.Map.Entry;
import java.util.UUID;

import minecrafttransportsimulator.baseclasses.Point3D;
import minecrafttransportsimulator.entities.instances.EntityVehicleF_Physics;
import minecrafttransportsimulator.mcinterface.AWrapperWorld;
import minecrafttransportsimulator.mcinterface.InterfaceManager;

/**
 * Remembers where vehicles were last seen, per world, so anything that needs to find a vehicle whose chunk isn't
 * loaded, like a vehicle phone, can find it.  Server only.
 * <p>
 * Each feature that needs this makes its own tracker, with its own file, and records vehicles under whatever ID it
 * knows them by: phones use the phone ID, which is kept when a vehicle is picked up and placed again, while something
 * that only cares about one placing of a vehicle could use its {@link EntityVehicleF_Physics#uniqueUUID}.  The feature
 * calls {@link #update} when it wants a position kept, typically whenever the vehicle is saved, {@link #forget} when
 * the vehicle is gone for good, and {@link #onWorldUnload} when a world unloads.
 * <p>
 * Positions are kept in memory until the world unloads, when they're written to the tracker's file next to the world's
 * MTS data.  They're never sent to clients, so players can't find out where everyone's vehicles are.
 *
 * @author HazedNapkin
 */
public final class VehicleLocationTracker {
    /**Positions closer than this to the one already recorded aren't recorded, so a parked vehicle doesn't mark the file as changed, in blocks.**/
    private static final double MIN_CHANGE = 1;

    private final String fileName;
    private final Map<AWrapperWorld, WorldLocations> worlds = new HashMap<>();

    /**Makes a tracker that saves to the file with this name, in each world's MTS data folder.**/
    public VehicleLocationTracker(String fileName) {
        this.fileName = fileName;
    }

    /**Records the vehicle's current position under the ID.  Does nothing on clients.**/
    public void update(EntityVehicleF_Physics vehicle, UUID id) {
        if (!vehicle.world.isClient()) {
            WorldLocations locations = get(vehicle.world);
            Point3D last = locations.positions.get(id);
            if (last == null || !last.isDistanceToCloserThan(vehicle.position, MIN_CHANGE)) {
                locations.positions.put(id, vehicle.position.copy());
                locations.dirty = true;
            }
        }
    }

    /**Forgets the vehicle with the ID in this world, for when it's gone for good, like being picked up.  Does nothing on clients.**/
    public void forget(AWrapperWorld world, UUID id) {
        if (!world.isClient()) {
            WorldLocations locations = get(world);
            if (locations.positions.remove(id) != null) {
                locations.dirty = true;
            }
        }
    }

    /**Where the vehicle with the ID was last seen in this world, or null if it never was.  Server only.**/
    public Point3D getLastPosition(AWrapperWorld world, UUID id) {
        return get(world).positions.get(id);
    }

    /**Saves and forgets the world, for when it unloads.  It's re-read if it loads again.**/
    public void onWorldUnload(AWrapperWorld world) {
        WorldLocations locations = worlds.remove(world);
        if (locations != null) {
            save(world, locations);
        }
    }

    private File getFile(AWrapperWorld world) {
        return new File(world.getDataFile().getParentFile(), fileName);
    }

    /**
     * Writes the positions if they've changed, one vehicle a line as "uuid x y z".  Writes to a
     * temporary file first and then swaps it in, so a crash mid-save can't leave a half-written file.
     */
    private void save(AWrapperWorld world, WorldLocations locations) {
        if (!locations.dirty) {
            return;
        }
        File file = getFile(world);
        File tempFile = new File(file.getParentFile(), fileName + ".tmp");
        try {
            file.getParentFile().mkdirs();
            try (BufferedWriter writer = Files.newBufferedWriter(tempFile.toPath(), StandardCharsets.UTF_8)) {
                for (Entry<UUID, Point3D> entry : locations.positions.entrySet()) {
                    Point3D position = entry.getValue();
                    writer.write(entry.getKey() + " " + position.x + " " + position.y + " " + position.z);
                    writer.newLine();
                }
            }
            Files.move(tempFile.toPath(), file.toPath(), StandardCopyOption.REPLACE_EXISTING);
            locations.dirty = false;
        } catch (IOException e) {
            InterfaceManager.coreInterface.logError("Could not save vehicle locations to " + file + ": " + e.getMessage());
        }
    }

    /**Reads the world's positions the first time they're needed.**/
    private WorldLocations get(AWrapperWorld world) {
        return worlds.computeIfAbsent(world, w -> {
            WorldLocations locations = new WorldLocations();
            File file = getFile(w);
            if (file.exists()) {
                try (BufferedReader reader = Files.newBufferedReader(file.toPath(), StandardCharsets.UTF_8)) {
                    String line;
                    while ((line = reader.readLine()) != null) {
                        String[] values = line.trim().split(" ");
                        if (values.length >= 4) {
                            try {
                                locations.positions.put(UUID.fromString(values[0]), new Point3D(Double.parseDouble(values[1]), Double.parseDouble(values[2]), Double.parseDouble(values[3])));
                            } catch (IllegalArgumentException e) {
                                //Corrupt line.  Skip it.
                            }
                        }
                    }
                } catch (IOException e) {
                    InterfaceManager.coreInterface.logError("Could not load vehicle locations from " + file + ": " + e.getMessage());
                }
            }
            return locations;
        });
    }

    private static class WorldLocations {
        final Map<UUID, Point3D> positions = new HashMap<>();
        boolean dirty;
    }
}
