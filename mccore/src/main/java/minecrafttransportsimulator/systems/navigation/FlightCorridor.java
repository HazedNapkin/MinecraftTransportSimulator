package minecrafttransportsimulator.systems.navigation;

/**
 * Works out how high an aircraft must fly to clear everything along a path of straight legs: the lowest floor such
 * that every block column within a radius of the legs is clear for a band of height above it.  An aircraft flying with
 * its bottom anywhere in that band, up to its top, then hits nothing on the way.
 * <p>
 * Columns are sampled on a grid a stride apart, lined up the same way for every leg so legs that cross share answers,
 * reaching far enough out that nothing a stride across within the radius goes unseen.
 * Each column costs one question of the terrain while it's clear above the floor found so far.  One that isn't raises
 * the floor a block at a time until it is, and the floor only goes up.  Columns checked before a raise were only
 * checked against the lower floor, so passes are repeated until one raises nothing; the {@link TerrainMap} remembers
 * every answer, so a repeat only asks again about columns checked against an older floor.
 * <p>
 * The work is done a slice at a time by {@link #step(long)}, and the answer is the same however it's sliced: time
 * only decides where a slice stops, never what's found.
 *
 * @author HazedNapkin
 */
public final class FlightCorridor {
    /**How much further than half a block's diagonal a column's middle may be from a leg to count, so no column the path touches is missed.**/
    private static final double COLUMN_REACH = 0.71;

    private final TerrainMap terrain;
    /**The legs' end points, as x, z pairs: leg i runs from point i to point i + 1.**/
    private final double[] points;
    private final double radius;
    private final int stride;
    private final double band;
    /**Highest the floor may go: nothing above it is asked about.**/
    private final double ceiling;
    private double floor;
    private boolean finished;

    //Where the scan has got to: the leg, and the column in the leg's grid.
    private int leg;
    private int gridX;
    private int gridZ;
    private boolean legStarted;
    private int minX;
    private int maxX;
    private int minZ;
    private int maxZ;
    private boolean raisedThisPass;
    private int columnsChecked;

    /**
     * Sets up the scan from the floor startY, with no floor above ceiling, of every column within radius blocks of the
     * legs between the points, given as x, z pairs, a stride of blocks apart.  The band is how much above the floor must
     * be clear, in blocks.
     */
    public FlightCorridor(TerrainMap terrain, double startY, double ceiling, double band, double radius, int stride, double... points) {
        if (points.length < 2 || points.length % 2 != 0) {
            throw new IllegalArgumentException("Points must be x, z pairs, at least one of them");
        }
        this.terrain = terrain;
        this.floor = startY;
        this.ceiling = ceiling;
        this.band = band;
        this.radius = radius;
        this.stride = Math.max(1, stride);
        //A single point is a leg to itself.
        this.points = points.length == 2 ? new double[] { points[0], points[1], points[0], points[1] } : points.clone();
    }

    /**
     * Scans for up to about maxNanos nanoseconds, always at least one column.  Returns true once it's finished, and
     * {@link #getFloor()} is the answer.
     */
    public boolean step(long maxNanos) {
        long startTime = System.nanoTime();
        do {
            if (finished) {
                return true;
            }
            if (!nextColumn()) {
                //A pass is done.  Go again if the floor rose during it, as columns before the rise were checked lower.
                if (!raisedThisPass) {
                    finished = true;
                    return true;
                }
                raisedThisPass = false;
                leg = 0;
                legStarted = false;
                continue;
            }
            checkColumn(gridX, gridZ);
        } while (System.nanoTime() - startTime < maxNanos);
        return finished;
    }

    /**Runs the scan to the end, however long it takes.**/
    public void finish() {
        while (!step(Long.MAX_VALUE)) {
            //Keep going.
        }
    }

    /**The floor found so far: the lowest height with the band clear above it in every column checked.**/
    public double getFloor() {
        return floor;
    }

    /**How many columns have been checked, passes repeated included.**/
    public int getColumnsChecked() {
        return columnsChecked;
    }

    /**Raises the floor until the band above it is clear in the column, or until it reaches the ceiling.**/
    private void checkColumn(int x, int z) {
        ++columnsChecked;
        while (floor < ceiling) {
            int y = (int) Math.floor(floor);
            if (terrain.isClear(x, y, z, floor - y, floor - y + band)) {
                return;
            }
            floor = Math.min(ceiling, y + 1);
            raisedThisPass = true;
        }
    }

    /**Moves on to the next column in the scan.  Returns false if the pass is done.**/
    private boolean nextColumn() {
        while (leg < points.length / 2 - 1) {
            double x1 = points[leg * 2];
            double z1 = points[leg * 2 + 1];
            double x2 = points[leg * 2 + 2];
            double z2 = points[leg * 2 + 3];
            if (!legStarted) {
                legStarted = true;
                minX = alignDown(Math.min(x1, x2) - radius - stride);
                maxX = (int) Math.ceil(Math.max(x1, x2) + radius + stride);
                minZ = alignDown(Math.min(z1, z2) - radius - stride);
                maxZ = (int) Math.ceil(Math.max(z1, z2) + radius + stride);
                gridX = minX;
                gridZ = minZ - stride;
            }
            while (true) {
                gridZ += stride;
                if (gridZ > maxZ) {
                    gridZ = minZ;
                    gridX += stride;
                    if (gridX > maxX) {
                        break;
                    }
                }
                //Reach out further by the diagonal of a stride less a block, so anything a stride across within the radius
                //has a column checked: the one checked may be that far from the one nearest the leg.
                if (getDistanceToLeg(gridX + 0.5, gridZ + 0.5, x1, z1, x2, z2) <= radius + COLUMN_REACH + (stride - 1) * Math.sqrt(2)) {
                    return true;
                }
            }
            ++leg;
            legStarted = false;
        }
        return false;
    }

    /**The grid line at or below the value, lined up on multiples of the stride.**/
    private int alignDown(double value) {
        return Math.floorDiv((int) Math.floor(value), stride) * stride;
    }

    /**
     * Returns true if every column within the radius of the straight leg between the points, a stride apart, is clear
     * between the heights.  For checking a short way across at a height already found, so all at once, not sliced.
     */
    public static boolean isLegClear(TerrainMap terrain, double x1, double z1, double x2, double z2, double radius, int stride, double bottomY, double topY) {
        FlightCorridor corridor = new FlightCorridor(terrain, bottomY, bottomY, topY - bottomY, radius, stride, x1, z1, x2, z2);
        int y = (int) Math.floor(bottomY);
        while (corridor.nextColumn()) {
            if (!terrain.isClear(corridor.gridX, y, corridor.gridZ, bottomY - y, topY - y)) {
                return false;
            }
        }
        return true;
    }

    private static double getDistanceToLeg(double x, double z, double x1, double z1, double x2, double z2) {
        double dx = x2 - x1;
        double dz = z2 - z1;
        double lengthSquared = dx * dx + dz * dz;
        double t = lengthSquared > 0 ? Math.max(0, Math.min(1, ((x - x1) * dx + (z - z1) * dz) / lengthSquared)) : 0;
        return Math.hypot(x - (x1 + t * dx), z - (z1 + t * dz));
    }
}
