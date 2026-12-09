package minecrafttransportsimulator.systems.navigation;

import java.util.ArrayList;
import java.util.List;

import minecrafttransportsimulator.baseclasses.LongIntMap;
import minecrafttransportsimulator.baseclasses.Point3D;

/**
 * Finds the nearest places along the water's edge that someone standing at a point can walk to: block columns of
 * ground beside open water, nearest first by how far they'd walk there.  For bringing something that floats to someone
 * on land, which pulls up in the water beside one of them.
 * <p>
 * It walks out a block at a time the four ways across, as a person can: on level ground, a block up, or a block down,
 * with room to stand, and never through liquid.  Ground beside a water surface no more than {@link Settings#maxDrop}
 * below it is a shore.  Shores too near one found before are passed over, so the few it keeps are spread out.  Someone
 * standing in water is on a shore where they are.
 * <p>
 * It works a column at a time, in the same order however it's sliced, so it finds the same shores however its time
 * is shared out.  What it asks of the world it asks of the {@link TerrainMap}, so planning that follows on the same
 * map doesn't ask again.
 *
 * @author HazedNapkin
 */
public final class ShoreFinder {
    /**The four ways across, as x and z steps, in the order they're tried.**/
    private static final int[][] DIRECTIONS = { { 0, 1 }, { 1, 0 }, { 0, -1 }, { -1, 0 } };
    /**The heights to step to from one column to the next, in the order they're tried: level, a step up, a step down.**/
    private static final int[] STEPS = { 0, 1, -1 };
    /**How many columns are walked between looks at the clock.  Looking costs more than a column.**/
    private static final int COLUMNS_PER_CHECK = 16;

    /**What a shore must be.**/
    public static final class Settings {
        /**Furthest to walk to a shore, in blocks.**/
        public double maxDistance = 24;
        /**Most shores to find, and how far apart they must be, in blocks.**/
        public int maxShores = 4;
        public double spacing = 6;
        /**How tall the walker is, which they need clear to walk, in blocks.**/
        public double headroom = 1.8;
        /**Furthest a water surface may be below the ground beside it, in blocks.**/
        public int maxDrop = 2;
    }

    /**A place on the water's edge.**/
    public static final class Shore {
        /**The middle of the column of ground, at the height of the ground, or where the walker is if they're in water.**/
        public final Point3D point;
        /**The yaw from there out over the water, or NaN for a walker in water, where every way is.**/
        public final double yaw;
        /**How far it is to walk there, in blocks.**/
        public final int distance;

        public Shore(Point3D point, double yaw, int distance) {
            this.point = point;
            this.yaw = yaw;
            this.distance = distance;
        }
    }

    private final TerrainMap terrain;
    private final Settings settings;
    private final Point3D from;
    /**Columns walked to, by {@link VehicleShape#columnKey}, each with 1.**/
    private final LongIntMap reached = new LongIntMap();
    /**The columns to walk on from, in the order they were reached, as x, height, z and distance, and the next to.**/
    private int[] queue = new int[256];
    private int head;
    private int tail;
    private final List<Shore> shores = new ArrayList<>();
    private boolean done;

    public ShoreFinder(TerrainMap terrain, Settings settings, Point3D from) {
        this.terrain = terrain;
        this.settings = settings;
        this.from = from.copy();
        int x = (int) Math.floor(from.x);
        int z = (int) Math.floor(from.z);
        int y = TerrainMap.getRestingY(from.y);
        if (terrain.isLiquid(x, y, z) || terrain.isLiquid(x, y - 1, z)) {
            //In the water already.
            shores.add(new Shore(this.from, Double.NaN, 0));
            done = true;
        } else {
            reach(x, y, z, 0);
        }
    }

    /**Walks on until it's done or maxNanos pass.  Returns true once it's done.**/
    public boolean step(long maxNanos) {
        long startTime = System.nanoTime();
        while (!done) {
            for (int i = 0; i < COLUMNS_PER_CHECK && !done; ++i) {
                walkFromNext();
            }
            if (System.nanoTime() - startTime >= maxNanos) {
                break;
            }
        }
        return done;
    }

    /**The shores found, nearest first.  Empty if there's none in reach.**/
    public List<Shore> getShores() {
        return shores;
    }

    /**Looks for water beside the next column reached, then walks on from it to the columns round it.**/
    private void walkFromNext() {
        if (head == tail || shores.size() >= settings.maxShores) {
            done = true;
            return;
        }
        int x = queue[head];
        int y = queue[head + 1];
        int z = queue[head + 2];
        int distance = queue[head + 3];
        head += 4;
        checkForWater(x, y, z, distance);
        if (distance + 1 > settings.maxDistance) {
            return;
        }
        for (int[] direction : DIRECTIONS) {
            int nextX = x + direction[0];
            int nextZ = z + direction[1];
            if (reached.containsKey(VehicleShape.columnKey(nextX, nextZ))) {
                continue;
            }
            for (int step : STEPS) {
                int nextY = y + step;
                if (canStand(nextX, nextY, nextZ)) {
                    reach(nextX, nextY, nextZ, distance + 1);
                    break;
                }
            }
        }
    }

    /**Adds it as a shore if open water is beside it, out of the way of any found before.**/
    private void checkForWater(int x, int y, int z, int distance) {
        for (int[] direction : DIRECTIONS) {
            int waterX = x + direction[0];
            int waterZ = z + direction[1];
            if (!terrain.isLoaded(waterX, waterZ)) {
                continue;
            }
            for (int waterY = y; waterY >= y - settings.maxDrop; --waterY) {
                if (terrain.isWaterSurface(waterX, waterY, waterZ)) {
                    Point3D point = new Point3D(x + 0.5, y, z + 0.5);
                    for (Shore shore : shores) {
                        if (Math.hypot(shore.point.x - point.x, shore.point.z - point.z) < settings.spacing) {
                            return;
                        }
                    }
                    shores.add(new Shore(point, Math.toDegrees(Math.atan2(direction[0], direction[1])), distance));
                    return;
                }
            }
        }
    }

    /**True if someone can stand at height y in the column: ground, no liquid, and room for them.**/
    private boolean canStand(int x, int y, int z) {
        return terrain.isLoaded(x, z) && terrain.isLandGround(x, y, z) && !terrain.isLiquid(x, y, z) && terrain.isClear(x, y, z, TerrainMap.STEP_CLEARANCE, settings.headroom);
    }

    private void reach(int x, int y, int z, int distance) {
        reached.put(VehicleShape.columnKey(x, z), 1);
        if (tail + 4 > queue.length) {
            //Shift what's left to the front, and grow if that's not room enough.
            int[] grown = queue.length - (tail - head) < 4 + queue.length / 4 ? new int[queue.length * 2] : queue;
            System.arraycopy(queue, head, grown, 0, tail - head);
            tail -= head;
            head = 0;
            queue = grown;
        }
        queue[tail] = x;
        queue[tail + 1] = y;
        queue[tail + 2] = z;
        queue[tail + 3] = distance;
        tail += 4;
    }
}
