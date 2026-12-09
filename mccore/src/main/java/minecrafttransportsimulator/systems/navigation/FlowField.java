package minecrafttransportsimulator.systems.navigation;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.PriorityQueue;

import minecrafttransportsimulator.baseclasses.LongIntMap;
import minecrafttransportsimulator.baseclasses.LongObjectMap;

/**
 * How far a vehicle has to drive between each surface cell near a centre point and a set of sources, going round
 * whatever's in the way and up and down hills.  It spreads out from the sources a slice at a time, like a flood.
 * <p>
 * It's quick and rough: it treats the vehicle as a point that needs {@link Settings#clearance} blocks of room round
 * it, and ignores how the vehicle turns.  That makes its distances never more than the real drive, so route searches
 * can use them as their estimate of the distance left, and it shows which way the drive goes from anywhere it reaches.
 * <p>
 * Cells are a block column and a surface height in it, so a road under a bridge and the bridge are different cells.
 * Moving to a neighbouring cell can climb {@link Settings#maxUp} and drop {@link Settings#maxDown}, in the direction
 * the vehicle drives, which is to the sources, as they're where it's going.
 *
 * @author HazedNapkin
 */
public final class FlowField {
    /**Furthest from a cell we can look for things in the way when working out how much room it has, in blocks.**/
    public static final int CLEARANCE_RANGE = 4;
    /**
     * The columns within {@link #CLEARANCE_RANGE}, other than the center, as {dx, dz}, nearest first, with the
     * distance from the center of the middle column to the nearest edge of each.
     */
    private static final int[][] CLEARANCE_OFFSETS;
    private static final double[] CLEARANCE_EDGES;
    static {
        List<int[]> offsets = new ArrayList<>();
        for (int dx = -CLEARANCE_RANGE; dx <= CLEARANCE_RANGE; ++dx) {
            for (int dz = -CLEARANCE_RANGE; dz <= CLEARANCE_RANGE; ++dz) {
                if ((dx != 0 || dz != 0) && Math.hypot(dx, dz) - 0.5 < CLEARANCE_RANGE) {
                    offsets.add(new int[] { dx, dz });
                }
            }
        }
        offsets.sort((a, b) -> Double.compare(Math.hypot(a[0], a[1]), Math.hypot(b[0], b[1])));
        CLEARANCE_OFFSETS = offsets.toArray(new int[0][]);
        CLEARANCE_EDGES = new double[CLEARANCE_OFFSETS.length];
        for (int i = 0; i < CLEARANCE_OFFSETS.length; ++i) {
            CLEARANCE_EDGES[i] = Math.hypot(CLEARANCE_OFFSETS[i][0], CLEARANCE_OFFSETS[i][1]) - 0.5;
        }
    }
    /**The 8 neighbouring columns, orthogonal first.**/
    private static final int[][] NEIGHBOURS = { { 1, 0 }, { -1, 0 }, { 0, 1 }, { 0, -1 }, { 1, 1 }, { 1, -1 }, { -1, 1 }, { -1, -1 } };
    /**What the caches give for a surface or column not yet asked about.**/
    private static final int UNKNOWN = -1;

    /**What the vehicle needs, and how far the flood spreads.**/
    public static final class Settings {
        /**Room the vehicle needs either side of the cell it's in, in blocks from the cell center to the nearest thing in the way.**/
        public double clearance;
        /**Height from the ground the vehicle needs clear, in blocks.**/
        public double headroom = 2;
        public int maxUp = 1;
        public int maxDown = 2;
        /**
         * How far from a cell to look for things in the way, in blocks, up to {@link #CLEARANCE_RANGE}.  Cells with
         * more room than this count as having this much.  Looking only as far as matters saves a lot of checks.
         */
        public double clearanceRange = CLEARANCE_RANGE;
        /**How far from the center the flood may spread, in blocks across.**/
        public double radius = 64;
        /**Furthest drive from the sources the flood spreads to, in blocks.**/
        public double maxDistance = Double.POSITIVE_INFINITY;
        /**Most cells to reach.**/
        public int maxCells = 40000;
        /**
         * Room the vehicle would like either side of the cell it's in, in blocks as for {@link #clearance}, and how much
         * more than its length each block through a cell with less costs, as a fraction.  The flood spreads the cheapest
         * way, which keeps off tight places where it can, and says what getting to the sources costs as well as how far
         * it is: see {@link FlowField#getCost}.
         */
        public double comfortableClearance;
        public double tightCost;
    }

    private final TerrainMap terrain;
    private final Settings settings;
    private final int centerX;
    private final int centerZ;
    /**Every cell reached, by {@link TerrainMap#blockKey}, in a map that looks them up without allocating.**/
    private final LongObjectMap<Cell> cells = new LongObjectMap<>();
    /**
     * The same cells in a HashMap, only so {@link #getCells} lists them in the order it always has.  Places to set off
     * from that are as good as each other are taken in that order, so another order would pick other routes.
     */
    private final Map<Long, Cell> cellOrder = new HashMap<>();
    /**
     * How much room each surface has, as the index in {@link #CLEARANCE_EDGES} of the nearest column that isn't open,
     * or the number of them for none in range, and whether each column's open at each height, as 1 or 0.
     */
    private final LongIntMap clearanceCache = new LongIntMap();
    private final LongIntMap openCache = new LongIntMap();
    /**Cells to spread from, each with the distance it was queued at, nearest first.**/
    private final PriorityQueue<Queued> open = new PriorityQueue<>((a, b) -> Double.compare(a.cost, b.cost));
    private boolean finished;
    /**Where the flood only needs to reach, and how far past it to carry on, if set: see {@link #setTarget}.**/
    private int[] target;
    private double targetMargin;
    private Cell targetCell;
    /**How many sources have been added.**/
    private int sourceCount;

    /**Makes a flood spreading out from no further than settings.radius from the center.  Add sources before stepping it.**/
    public FlowField(TerrainMap terrain, Settings settings, int centerX, int centerZ) {
        this.terrain = terrain;
        this.settings = settings;
        this.centerX = centerX;
        this.centerZ = centerZ;
    }

    /**
     * Adds a source, at the extra distance.  Returns false and adds nothing if the vehicle can't be there, as
     * it isn't a surface or hasn't the room.
     */
    public boolean addSource(int x, int y, int z, double extraDistance) {
        if (!isPassable(x, y, z)) {
            return false;
        }
        reach(x, y, z, null, extraDistance, extraDistance);
        ++sourceCount;
        return true;
    }

    /**
     * Has the flood stop once it's spread margin blocks past the first cell it reaches within radius columns of x,z and a
     * block of y, rather than spreading as far as it may.  For floods that only need to reach one place, like where a
     * vehicle that's already nearby is.  Call before stepping.
     */
    public void setTarget(int x, int y, int z, int radius, double margin) {
        target = new int[] { x, y, z, radius };
        targetMargin = margin;
    }

    /**The cell the flood reached nearest its target, if it's set and the flood got there, or null.**/
    public Cell getTargetCell() {
        return targetCell;
    }

    /**Spreads the flood until it's done or maxNanos pass.  Returns true once it's done.**/
    public boolean step(long maxNanos) {
        long startTime = System.nanoTime();
        while (!finished && System.nanoTime() - startTime < maxNanos) {
            Queued queued = open.poll();
            if (queued == null || cells.size() >= settings.maxCells) {
                finished = true;
                break;
            }
            Cell current = queued.cell;
            //Skip cells already spread from, or reached more cheaply since this was queued.
            if (current.closed || queued.cost > current.cost) {
                continue;
            }
            current.closed = true;
            if (target != null && targetCell == null && Math.abs(current.x - target[0]) <= target[3] && Math.abs(current.z - target[2]) <= target[3] && Math.abs(current.y - target[1]) <= 1) {
                targetCell = current;
                settings.maxDistance = Math.min(settings.maxDistance, current.distance + targetMargin);
            }
            for (int i = 0; i < NEIGHBOURS.length; ++i) {
                spreadTo(current, NEIGHBOURS[i][0], NEIGHBOURS[i][1], i >= 4);
            }
        }
        return finished;
    }

    /**Spreads the flood until it's done.  For tests and anything else that can wait.**/
    public void finish() {
        while (!step(Long.MAX_VALUE)) {
        }
    }

    public boolean isFinished() {
        return finished;
    }

    /**
     * Reaches the neighbouring column from the cell, at each surface in it the vehicle could drive between it and
     * the cell.  Going diagonally needs both columns beside the corner open too, so it doesn't cut corners.
     */
    private void spreadTo(Cell current, int dx, int dz, boolean diagonal) {
        int x = current.x + dx;
        int z = current.z + dz;
        if (Math.hypot(x - centerX, z - centerZ) > settings.radius) {
            return;
        }
        //Heights the neighbour may be at.  Driving from it to us climbs what it's below us, and the other way round.
        int below = settings.maxUp;
        int above = settings.maxDown;
        //The columns beside the corner are passed on the way, so they're open by the same heights.
        if (diagonal && (!terrain.isOpen(current.x + dx, current.y, current.z, above, below, settings.headroom) || !terrain.isOpen(current.x, current.y, current.z + dz, above, below, settings.headroom))) {
            return;
        }
        double step = diagonal ? Math.sqrt(2) : 1;
        double distance = current.distance + step;
        if (distance > settings.maxDistance) {
            return;
        }
        for (int y = current.y + above; y >= current.y - below; --y) {
            if (isPassable(x, y, z)) {
                double weight = getClearance(x, y, z) < settings.comfortableClearance ? 1 + settings.tightCost : 1;
                reach(x, y, z, current, distance, current.cost + step * weight);
            }
        }
    }

    private void reach(int x, int y, int z, Cell from, double distance, double cost) {
        long key = TerrainMap.blockKey(x, y, z);
        Cell cell = cells.get(key);
        if (cell == null) {
            cell = new Cell(x, y, z);
            cells.put(key, cell);
            cellOrder.put(key, cell);
        } else if (cell.closed || cost >= cell.cost) {
            return;
        }
        cell.distance = distance;
        cell.cost = cost;
        cell.next = from;
        cell.source = from != null ? from.source : sourceCount;
        open.add(new Queued(cell, cost));
    }

    /**Returns true if the vehicle could be at the surface: it's a surface, and it has the room.**/
    public boolean isPassable(int x, int y, int z) {
        return terrain.isSurface(x, y, z, settings.headroom) && getClearance(x, y, z) >= settings.clearance;
    }

    private boolean isOpen(int x, int y, int z) {
        long key = TerrainMap.blockKey(x, y, z);
        int open = openCache.get(key, UNKNOWN);
        if (open == UNKNOWN) {
            open = terrain.isOpen(x, y, z, settings.maxUp, settings.maxDown, settings.headroom) ? 1 : 0;
            openCache.put(key, open);
        }
        return open == 1;
    }

    /**
     * How much room the vehicle has at the surface: the distance from the cell's center to the nearest edge of a
     * column it couldn't have a wheel in at this height, up to {@link Settings#clearanceRange}.
     */
    public double getClearance(int x, int y, int z) {
        long key = TerrainMap.blockKey(x, y, z);
        double range = Math.min(settings.clearanceRange, CLEARANCE_RANGE);
        int nearest = clearanceCache.get(key, UNKNOWN);
        if (nearest == UNKNOWN) {
            //Columns are checked nearest first, so the first that isn't open is the nearest.
            nearest = CLEARANCE_EDGES.length;
            for (int i = 0; i < CLEARANCE_OFFSETS.length && CLEARANCE_EDGES[i] < range; ++i) {
                if (!isOpen(x + CLEARANCE_OFFSETS[i][0], y, z + CLEARANCE_OFFSETS[i][1])) {
                    nearest = i;
                    break;
                }
            }
            clearanceCache.put(key, nearest);
        }
        return nearest < CLEARANCE_EDGES.length ? CLEARANCE_EDGES[nearest] : range;
    }

    /**The cell at the surface, or null if the flood hasn't reached it.**/
    public Cell getCell(int x, int y, int z) {
        return cells.get(TerrainMap.blockKey(x, y, z));
    }

    /**
     * The distance to the sources from the column, at the surface nearest y within tolerance blocks of it, or
     * infinity if the flood hasn't reached any of those.
     */
    public double getDistance(int x, int y, int z, int tolerance) {
        for (int offset = 0; offset <= tolerance; ++offset) {
            Cell cell = getCell(x, y + offset, z);
            if (cell == null && offset > 0) {
                cell = getCell(x, y - offset, z);
            }
            if (cell != null) {
                return cell.distance;
            }
        }
        return Double.POSITIVE_INFINITY;
    }

    /**
     * What getting to the sources from the column costs, at the surface nearest y within tolerance blocks of it, or
     * infinity if the flood hasn't reached any of those: the distance, plus {@link Settings#tightCost} for each block of
     * it through tight places.
     */
    public double getCost(int x, int y, int z, int tolerance) {
        for (int offset = 0; offset <= tolerance; ++offset) {
            Cell cell = getCell(x, y + offset, z);
            if (cell == null && offset > 0) {
                cell = getCell(x, y - offset, z);
            }
            if (cell != null) {
                return cell.cost;
            }
        }
        return Double.POSITIVE_INFINITY;
    }

    /**How many cells the flood has reached so far.**/
    public int getCellCount() {
        return cells.size();
    }

    /**Every cell the flood has reached so far.**/
    public List<Cell> getCells() {
        return new ArrayList<>(cellOrder.values());
    }

    private static final class Queued {
        public final Cell cell;
        public final double cost;

        public Queued(Cell cell, double cost) {
            this.cell = cell;
            this.cost = cost;
        }
    }

    /**A surface the flood has reached, how far it is from the sources, and the next cell towards them.**/
    public static final class Cell {
        public final int x;
        public final int y;
        public final int z;
        public double distance = Double.POSITIVE_INFINITY;
        /**What getting to the sources from here the cheapest way costs: see {@link FlowField#getCost}.**/
        public double cost = Double.POSITIVE_INFINITY;
        /**The next cell on the way to the sources, or null for a source.**/
        public Cell next;
        /**Which source the way from here leads to, numbered in the order they were added.**/
        public int source;
        private boolean closed;

        private Cell(int x, int y, int z) {
            this.x = x;
            this.y = y;
            this.z = z;
        }

        /**
         * The yaw from this cell to the next one, which is the way the vehicle drives if the flood goes towards
         * the sources, or the way it comes from if it goes away from them.  NaN for a source.
         */
        public double getYawToNext() {
            return next == null ? Double.NaN : Math.toDegrees(Math.atan2(next.x - x, next.z - z));
        }

        public boolean isClosed() {
            return closed;
        }
    }
}
