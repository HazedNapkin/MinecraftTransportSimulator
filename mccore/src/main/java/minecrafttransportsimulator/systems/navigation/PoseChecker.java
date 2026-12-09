package minecrafttransportsimulator.systems.navigation;

import minecrafttransportsimulator.baseclasses.LongIntMap;
import minecrafttransportsimulator.baseclasses.LongPairIntMap;
import minecrafttransportsimulator.baseclasses.Point3D;
import minecrafttransportsimulator.baseclasses.RotationMatrix;
import minecrafttransportsimulator.mcinterface.AWrapperWorld;
import minecrafttransportsimulator.systems.navigation.VehicleShape.Columns;

/**
 * Checks whether a vehicle fits at a pose: its origin at any point, its wheels on the ground at a block height,
 * and facing any yaw.  It checks every block column the vehicle's shape covers there, so it accounts for the
 * vehicle's length, width and overhangs whichever way it faces.
 * <p>
 * Parking is strict: everything clear and every wheel on level ground, as the vehicle is put there.  Driving
 * lets the body pass over low bumps, pitch up onto steps, and wheels roll through dips, as it does when driving, and
 * wheels run on any ground {@link TerrainMap#isGround} allows, like a bridge of bottom slabs.  Being strict, parking
 * isn't on slabs, as nothing lower than {@link #PARKING_CLEARANCE} may be in the way.
 * <p>
 * What's ground, to park or drive on, goes by the terrain's {@link Medium}: solid tops, water surfaces, or both.  A
 * vehicle that only floats climbs nothing, as out of the water it's aground.
 *
 * @author HazedNapkin
 */
public final class PoseChecker {
    /**Height the vehicle is placed above the ground when teleported, so nothing lower needs to be clear.**/
    public static final double PARKING_CLEARANCE = 0.1;
    /**
     * Height above the ground at y an aircraft landing on a low top in block y, like a bottom slab, needs clear: as
     * much again above the top of the slab, which its wheels come down on.
     */
    private static final double LOW_TOP_LANDING_CLEARANCE = AWrapperWorld.LOW_TOP_HEIGHT + PARKING_CLEARANCE;
    /**
     * Yaws to try landing an aircraft at, as offsets from the one it'd like: as it'd like, side-on both ways,
     * reversed, then the diagonals.
     */
    private static final double[] LANDING_YAW_ORDER = { 0, 90, -90, 180, 45, -45, 135, -135 };
    /**How far apart the yaws an aircraft turns through on its way down are checked, in degrees.**/
    private static final double LANDING_TURN_STEP = 15;
    /**What {@link #drivableColumns} gives for a column and range not yet checked.**/
    private static final int UNKNOWN = -1;

    public final TerrainMap terrain;
    public final VehicleShape shape;
    /**Block columns no part of the vehicle may be in, keyed by {@link VehicleShape#columnKey(int, int)}, each with 1.**/
    private final LongIntMap keptClear = new LongIntMap();
    /**
     * Whether a column can be driven through at a height, as 1 or 0, by {@link TerrainMap#blockKey} and the height
     * range needed clear in eighths, as {@link TerrainMap#isClear} rounds it.  Driving checks the same columns over and
     * over, and this answers each in one lookup rather than the several the check takes, without allocating.
     */
    private final LongPairIntMap drivableColumns = new LongPairIntMap();
    /**
     * The columns the vehicle covers and those under its wheels at the pose being checked, filled again for each pose
     * so checking one allocates nothing.  No check calls another while it's using these.
     */
    private final Columns footprint = new Columns();
    private final Columns supports = new Columns();
    /**True if the vehicle climbs a block, so driving lets a wheel up onto a step and the body pitch up onto it.**/
    private boolean climbsSteps = true;

    public PoseChecker(TerrainMap terrain, VehicleShape shape) {
        this.terrain = terrain;
        this.shape = shape;
        this.climbsSteps = terrain.getMedium().onLand;
    }

    /**
     * Keeps the vehicle out of every block column within radius blocks of the position, square on.  Used to keep
     * it off someone standing there, like the player a summoned vehicle comes to, as a long vehicle swinging round
     * could sweep right through them.
     */
    public void keepClear(Point3D position, double radius) {
        keepClear(position.x - radius, position.z - radius, position.x + radius, position.z + radius);
    }

    /**
     * Keeps the vehicle out of every block column overlapped by the horizontal box from minX, minZ to maxX, maxZ.
     * Used to route round stationary obstacles like parked vehicles when replanning.
     */
    public void keepClear(double minX, double minZ, double maxX, double maxZ) {
        for (int x = (int) Math.floor(minX); x <= (int) Math.floor(maxX); ++x) {
            for (int z = (int) Math.floor(minZ); z <= (int) Math.floor(maxZ); ++z) {
                keptClear.put(VehicleShape.columnKey(x, z), 1);
            }
        }
        drivableColumns.clear();
    }

    /**
     * Sets how many whole blocks the vehicle climbs (see {@link VehicleKinematics#getMaxUp()}).  One that climbs none
     * can't have a wheel up on a step a block high while driving, nor pitch up onto one, and nor can one that only
     * floats.  Set it before checking poses.
     */
    public void setMaxUp(int maxUp) {
        boolean climbs = maxUp > 0 && terrain.getMedium().onLand;
        if (climbsSteps != climbs) {
            climbsSteps = climbs;
            drivableColumns.clear();
        }
    }

    /**
     * Returns true if the vehicle can be placed with its origin over x,z, its wheels on the ground at height y, facing
     * the yaw.  Ground here is a solid top or a water surface, as the terrain's medium allows: see {@link TerrainMap#isParkingGround}.
     */
    public boolean canPark(double x, int y, double z, double yaw) {
        if (!terrain.isParkingGround((int) Math.floor(x), y, (int) Math.floor(z))) {
            return false;
        }
        shape.getFootprint(x, z, yaw, 0, footprint);
        for (int i = 0; i < footprint.count; ++i) {
            if (isBlocked(footprint.x[i], footprint.z[i], y) || !terrain.isClear(footprint.x[i], y, footprint.z[i], Math.max(footprint.low[i], PARKING_CLEARANCE), footprint.high[i])) {
                return false;
            }
        }
        shape.getSupports(x, z, yaw, supports);
        for (int i = 0; i < supports.count; ++i) {
            if (!terrain.isParkingGround(supports.x[i], y, supports.z[i])) {
                return false;
            }
        }
        return true;
    }

    /**
     * Returns true if the vehicle can drive with its origin over x,z, its wheels at height y, facing the yaw.
     * Parts of it may hang over terrain up to {@link TerrainMap#STEP_CLEARANCE} high, or over a step it can
     * pitch up onto, and each wheel may be on the ground, on a step, or in a dip it rolls through.  Steps are only for
     * a vehicle that climbs them (see {@link #setMaxUp}).
     */
    public boolean canDrive(double x, int y, double z, double yaw) {
        return canDrive(x, y, z, yaw, 0);
    }

    /**
     * Like {@link #canDrive(double, int, double, double)}, but keeping the margin, in blocks, further off things than
     * the vehicle's shape needs, so it still clears them if it strays that far off where it's meant to be.
     */
    public boolean canDrive(double x, int y, double z, double yaw, double margin) {
        if (!terrain.isGround((int) Math.floor(x), y, (int) Math.floor(z))) {
            return false;
        }
        shape.getFootprint(x, z, yaw, margin, footprint);
        for (int i = 0; i < footprint.count; ++i) {
            if (!canDriveThrough(footprint.x[i], footprint.z[i], footprint.low[i], footprint.high[i], y)) {
                return false;
            }
        }
        shape.getSupports(x, z, yaw, supports);
        for (int i = 0; i < supports.count; ++i) {
            int supportX = supports.x[i];
            int supportZ = supports.z[i];
            if (!terrain.isGround(supportX, y, supportZ) && !(climbsSteps && terrain.isGround(supportX, y + 1, supportZ)) && !terrain.isGround(supportX, y - 1, supportZ)) {
                return false;
            }
        }
        return true;
    }

    /**
     * Returns true if an aircraft facing the yaw can come straight down from its origin being at fromY to land with its
     * origin over x,z and its wheels on the ground at height y.  Every column it covers must be clear all the way down,
     * and each wheel must come down within a block of that ground, so it doesn't land half off a ledge.  Ground is as
     * {@link TerrainMap#isLandGround} has it, so a deck of bottom slabs is ground to land on, as it is to drive on.  It
     * comes down onto the slabs' tops, half a block up, settling as it lands rather than being put there.
     */
    public boolean canLand(double x, int y, double z, double yaw, double fromY) {
        if (!isClearDown(x, y, z, yaw, fromY)) {
            return false;
        }
        shape.getSupports(x, z, yaw, supports);
        for (int i = 0; i < supports.count; ++i) {
            if (!terrain.isLandGround(supports.x[i], y, supports.z[i]) && !terrain.isLandGround(supports.x[i], y - 1, supports.z[i])) {
                return false;
            }
        }
        return true;
    }

    /**
     * Picks the yaw for an aircraft facing currentYaw to land at over x,z on the ground at y, coming down from its
     * origin being at fromY (see {@link #canLand}).  Yaws are tried round from the one it'd like.
     * <p>
     * It prefers a yaw it can turn to smoothly on the way down, which needs every yaw it turns through to be clear all
     * the way down too.  Returns {yaw, 1} for one of those.  Failing that, it returns {yaw, 0} for the first it can land
     * at once it's finished turning, as it can turn up at cruise height where there's nothing in the way.  Returns null
     * if it can't land here at all.
     */
    public double[] findLandingYaw(double x, int y, double z, double preferredYaw, double currentYaw, double fromY) {
        double[] turnFirst = null;
        for (double offset : LANDING_YAW_ORDER) {
            double yaw = RotationMatrix.clampAngle(preferredYaw + offset);
            if (canLand(x, y, z, yaw, fromY)) {
                if (canTurnOnWayDown(x, y, z, currentYaw, yaw, fromY)) {
                    return new double[] { yaw, 1 };
                }
                if (turnFirst == null) {
                    turnFirst = new double[] { yaw, 0 };
                }
            }
        }
        return turnFirst;
    }

    /**
     * Returns true if every yaw an aircraft turns through from fromYaw to toYaw, the short way round as the flight
     * turns, has room all the way down from its origin being at fromY to the ground at height y.
     */
    private boolean canTurnOnWayDown(double x, int y, double z, double fromYaw, double toYaw, double fromY) {
        double turn = RotationMatrix.clampAngle(toYaw - fromYaw);
        int steps = (int) Math.ceil(Math.abs(turn) / LANDING_TURN_STEP);
        for (int i = 0; i < steps; ++i) {
            if (!isClearDown(x, y, z, fromYaw + turn * i / steps, fromY)) {
                return false;
            }
        }
        return true;
    }

    /**
     * Returns true if every column the aircraft covers facing the yaw is clear from the ground at y up to it, from its
     * origin being at fromY.  Over a low top in block y, like a bottom slab, it only needs to be clear above the slab.
     */
    private boolean isClearDown(double x, int y, double z, double yaw, double fromY) {
        double descent = fromY + shape.bottom - y;
        shape.getFootprint(x, z, yaw, 0, footprint);
        for (int i = 0; i < footprint.count; ++i) {
            int columnX = footprint.x[i];
            int columnZ = footprint.z[i];
            double clearance = terrain.isLowTop(columnX, y, columnZ) ? LOW_TOP_LANDING_CLEARANCE : PARKING_CLEARANCE;
            if (terrain.isLiquid(columnX, y, columnZ) || !terrain.isClear(columnX, y, columnZ, Math.max(footprint.low[i], clearance), descent + footprint.high[i])) {
                return false;
            }
        }
        return true;
    }

    /**
     * True if the vehicle can drive through the column at x,z at height y, where the part of it over the column spans
     * columnLow to high: it's not blocked, and that part clears the terrain there, or would on a step it can pitch up onto.
     */
    private boolean canDriveThrough(int x, int z, double columnLow, double high, int y) {
        double low = Math.max(columnLow, TerrainMap.STEP_CLEARANCE);
        int rangeKey = ((int) Math.floor(low * 8) << 16) | ((int) Math.ceil(high * 8) & 0xFFFF);
        long key = TerrainMap.blockKey(x, y, z);
        int drivable = drivableColumns.get(key, rangeKey, UNKNOWN);
        if (drivable == UNKNOWN) {
            drivable = !isBlocked(x, z, y) && (terrain.isClear(x, y, z, low, high) || (climbsSteps && terrain.isSolid(x, y, z) && terrain.isClear(x, y + 1, z, low, high))) ? 1 : 0;
            drivableColumns.put(key, rangeKey, drivable);
        }
        return drivable == 1;
    }

    /**True if the vehicle can't be in the column at x,z at all at height y: it's kept clear, unloaded, or liquid.**/
    private boolean isBlocked(int x, int z, int y) {
        return keptClear.containsKey(VehicleShape.columnKey(x, z)) || !terrain.isLoaded(x, z) || terrain.isLiquid(x, y, z);
    }
}
