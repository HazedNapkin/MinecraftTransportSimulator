package minecrafttransportsimulator.systems.navigation;

import minecrafttransportsimulator.baseclasses.LongIntMap;
import minecrafttransportsimulator.baseclasses.LongPairIntMap;
import minecrafttransportsimulator.baseclasses.Point3D;
import minecrafttransportsimulator.mcinterface.AWrapperWorld;

/**
 * What route planning knows about the blocks round where it's planning, cached, as planning asks about the same
 * blocks again and again.  Make one per plan, so the cache never goes stale by much.
 * <p>
 * A surface is somewhere a wheel can rest: a block with a solid top, and room above it.  Its height is the y of the
 * block the wheel sits in, so a surface at y is the top of the solid block at y - 1.  A column can have several, like
 * a road with a bridge over it, so heights are always looked up near a height we already have.
 * <p>
 * Heights are whole blocks, and a wheel at height y may really be up to half a block higher: on a bottom slab or a
 * carpet on the ground at y, which it rolls over, or on a bottom slab at y with nothing under it, like a slab bridge.
 * Both are lower than {@link #STEP_CLEARANCE}, so the body is checked clear of them either way.
 * <p>
 * What counts as ground goes by the {@link Medium} of the vehicle it's planning for.  On water, the surface is the top
 * of the top liquid block, as MTS floats a vehicle on any liquid block as if it were a full one, whatever its level.
 *
 * @author HazedNapkin
 */
public final class TerrainMap {
    public static final int NO_SURFACE = Integer.MIN_VALUE;
    /**
     * Height above a surface that things may stick up without blocking it, in blocks.  Wheels roll over slabs,
     * carpets and snow lower than this, and the body passes over them.
     */
    public static final double STEP_CLEARANCE = 0.6;
    /**
     * Fewest blocks a low top like a bottom slab must be above solid ground to count as ground with nothing solid under
     * it (see {@link #isLandGround}).  Three, so planning's usual looks one and two blocks above the ground need no lookup
     * to rule a low top out.
     */
    private static final int LOW_TOP_DROP = 3;
    /**What the caches give for something not yet asked.  Block flags are never negative, and the other answers are 0 or 1.**/
    private static final int UNKNOWN = -1;

    private final ITerrainQuery query;
    /**What counts as ground: solid tops, water surfaces, or both.**/
    private final Medium medium;
    /**
     * What each block is, as {@link ITerrainQuery#getBlock} flags.  Solid and liquid are asked together, as they're one
     * lookup.  Planning asks these caches millions of times a plan, so they're primitive maps that allocate nothing.
     */
    private final LongIntMap blockCache = new LongIntMap();
    /**Whether each block column is clear over each height range, by {@link #blockKey} and the range in eighths, as 1 or 0.**/
    private final LongPairIntMap clearCache = new LongPairIntMap();
    /**Whether each chunk is loaded, keyed by {@link VehicleShape#columnKey(int, int)} of the chunk, as 1 or 0.**/
    private final LongIntMap loadedCache = new LongIntMap();

    /**What a land vehicle can drive on, as nearly every vehicle is.**/
    public TerrainMap(ITerrainQuery query) {
        this(query, Medium.LAND);
    }

    /**What a vehicle of the medium can drive on.**/
    public TerrainMap(ITerrainQuery query, Medium medium) {
        this.query = query;
        this.medium = medium;
    }

    public Medium getMedium() {
        return medium;
    }

    /**Returns true if the block has a solid top to stand on.**/
    public boolean isSolid(int x, int y, int z) {
        return (getBlock(x, y, z) & ITerrainQuery.SOLID) != 0;
    }

    public boolean isLiquid(int x, int y, int z) {
        return (getBlock(x, y, z) & ITerrainQuery.LIQUID) != 0;
    }

    /**
     * Returns true if the vehicle can rest at height y in the column, leaving aside what's above: on ground for a land
     * vehicle ({@link #isLandGround}), on a water surface for one that floats ({@link #isWaterSurface}), or either for
     * one that does both.
     */
    public boolean isGround(int x, int y, int z) {
        switch (medium) {
            case WATER:
                return isWaterSurface(x, y, z);
            case AMPHIBIOUS:
                return isLandGround(x, y, z) || isWaterSurface(x, y, z);
            default:
                return isLandGround(x, y, z);
        }
    }

    /**
     * Returns true if a vehicle can be put at height y in the column: on the solid top of the block below, or for one
     * that floats, on a water surface.  Stricter than {@link #isGround}, as it's not on anything a wheel rolls over.
     */
    public boolean isParkingGround(int x, int y, int z) {
        return (medium.onLand && isSolid(x, y - 1, z)) || (medium.onWater && isWaterSurface(x, y, z));
    }

    /**
     * Returns true if height y in the column is the top of water: liquid in the block below, and nothing liquid or
     * standing on it in the block itself.  MTS floats a vehicle on any liquid block as if it were full, so that's where
     * one rests.  Unlike on land, nothing low is rolled over: a slab on the water is in the way of a hull.
     */
    public boolean isWaterSurface(int x, int y, int z) {
        return (getBlock(x, y - 1, z) & ITerrainQuery.LIQUID) != 0 && (getBlock(x, y, z) & (ITerrainQuery.LIQUID | ITerrainQuery.SOLID | ITerrainQuery.LOW_TOP)) == 0;
    }

    /**
     * Returns true if a wheel, or someone's feet, can rest at height y in the column, leaving aside what's above: on
     * the solid top of the block below, or on a low top in the block itself, like a bottom slab with nothing under it.
     * <p>
     * Low tops only count over liquid, or over a drop at least {@link #LOW_TOP_DROP} blocks deep, as a slab bridge is.
     * Planning keeps asking about the heights just above the ground, and looking for a low top there would cost a world
     * lookup each, for slab decks low over dry ground, which are rare and are left out.  Of the blocks still to ask
     * about, those already known are asked first, so mostly none costs a lookup; the order doesn't change the answer.
     */
    public boolean isLandGround(int x, int y, int z) {
        int below = getBlock(x, y - 1, z);
        if ((below & ITerrainQuery.SOLID) != 0) {
            return true;
        } else if ((below & ITerrainQuery.LIQUID) != 0) {
            return isLowTop(x, y, z);
        } else if (blockCache.containsKey(blockKey(x, y, z))) {
            return isLowTop(x, y, z) && isDrop(x, y, z);
        } else {
            return isDrop(x, y, z) && isLowTop(x, y, z);
        }
    }

    /**True if nothing is solid on top in the {@link #LOW_TOP_DROP} blocks under height y.**/
    private boolean isDrop(int x, int y, int z) {
        for (int depth = 1; depth <= LOW_TOP_DROP; ++depth) {
            if (isSolid(x, y - depth, z)) {
                return false;
            }
        }
        return true;
    }

    /**Returns true if the block has a low flat top inside it, like a bottom slab: see {@link ITerrainQuery#LOW_TOP}.**/
    public boolean isLowTop(int x, int y, int z) {
        return (getBlock(x, y, z) & ITerrainQuery.LOW_TOP) != 0;
    }

    private int getBlock(int x, int y, int z) {
        long key = blockKey(x, y, z);
        int block = blockCache.get(key, UNKNOWN);
        if (block == UNKNOWN) {
            block = query.getBlock(x, y, z);
            blockCache.put(key, block);
        }
        return block;
    }

    /**Returns true if the column's chunk is loaded.**/
    public boolean isLoaded(int x, int z) {
        long key = VehicleShape.columnKey(x >> 4, z >> 4);
        int loaded = loadedCache.get(key, UNKNOWN);
        if (loaded == UNKNOWN) {
            loaded = query.isLoaded(x, z) ? 1 : 0;
            loadedCache.put(key, loaded);
        }
        return loaded == 1;
    }

    /**
     * Returns true if nothing in the block column at x,z collides between low and high above height y.
     * Heights are rounded outwards to 1/8 of a block so nearby checks share cached results.
     */
    public boolean isClear(int x, int y, int z, double low, double high) {
        int lowEighths = (int) Math.floor(low * 8);
        int highEighths = (int) Math.ceil(high * 8);
        if (highEighths <= lowEighths) {
            return true;
        }
        long key = blockKey(x, y, z);
        int rangeKey = (lowEighths << 16) | (highEighths & 0xFFFF);
        int clear = clearCache.get(key, rangeKey, UNKNOWN);
        if (clear == UNKNOWN) {
            clear = query.isClear(x, z, y + lowEighths / 8D, y + highEighths / 8D) ? 1 : 0;
            clearCache.put(key, rangeKey, clear);
        }
        return clear == 1;
    }

    /**
     * Returns true if the vehicle can rest at height y in the column ({@link #isGround}), with headroom blocks clear
     * above it from {@link #STEP_CLEARANCE} up.  Unloaded columns never count, nor liquid at the height itself, so
     * nothing is planned to be under water.
     */
    public boolean isSurface(int x, int y, int z, double headroom) {
        return isLoaded(x, z) && isGround(x, y, z) && !isLiquid(x, y, z) && isClear(x, y, z, STEP_CLEARANCE, headroom);
    }

    /**
     * Finds the surface in the column from refY - down to refY + up, nearest refY first, and the higher
     * first of two as near.  Returns {@link #NO_SURFACE} if there isn't one.
     */
    public int findSurface(int x, int z, int refY, int up, int down, double headroom) {
        for (int offset = 0; offset <= Math.max(up, down); ++offset) {
            if (offset <= up && isSurface(x, refY + offset, z, headroom)) {
                return refY + offset;
            }
            if (offset > 0 && offset <= down && isSurface(x, refY - offset, z, headroom)) {
                return refY - offset;
            }
        }
        return NO_SURFACE;
    }

    /**
     * Returns true if a vehicle at height y could have a wheel in the column: there's a surface no more than
     * up above y or down below it.  Columns that aren't open are in the way.
     */
    public boolean isOpen(int x, int y, int z, int up, int down, double headroom) {
        return findSurface(x, z, y, up, down, headroom) != NO_SURFACE;
    }

    /**Returns true if no block is in the way on the straight line between the points.  Not cached, as lines are rarely asked twice.**/
    public boolean isLineClear(Point3D from, Point3D to) {
        return query.isLineClear(from.x, from.y, from.z, to.x, to.y, to.z);
    }

    /**
     * Returns the height of the surface something resting at y is on, like a player's feet.  That's the block it's in,
     * except on a block a little short of full, like a dirt path, where it's just under the top of the block below.
     */
    public static int getRestingY(double y) {
        return (int) Math.floor(y + AWrapperWorld.NEAR_FULL_GAP);
    }

    public static long blockKey(int x, int y, int z) {
        return ((long) (x & 0x3FFFFFF) << 38) | ((long) (z & 0x3FFFFFF) << 12) | (y & 0xFFF);
    }
}
