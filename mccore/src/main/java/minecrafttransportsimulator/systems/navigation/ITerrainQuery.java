package minecrafttransportsimulator.systems.navigation;

import minecrafttransportsimulator.baseclasses.BoundingBox;
import minecrafttransportsimulator.baseclasses.Point3D;
import minecrafttransportsimulator.mcinterface.AWrapperWorld;

/**
 * The block questions route planning asks of the world.  Planning only goes through this, so it can be run
 * against a made-up world in tests.  Answers aren't cached here: callers cache what they need.
 *
 * @author HazedNapkin
 */
public interface ITerrainQuery {
    /**
     * Flags from {@link #getBlock}: the block has a solid top to stand on, it has a low flat top to stand on inside the
     * block itself (see {@link AWrapperWorld#BLOCK_LOW_TOP}), and it's a liquid.
     */
    int SOLID = AWrapperWorld.BLOCK_SOLID_TOP;
    int LOW_TOP = AWrapperWorld.BLOCK_LOW_TOP;
    int LIQUID = AWrapperWorld.BLOCK_LIQUID;

    /**Returns what the block is, as {@link #SOLID}, {@link #LOW_TOP} and {@link #LIQUID} flags.  One world lookup answers all.**/
    int getBlock(int x, int y, int z);

    /**Returns true if nothing in the block column at x,z collides between the heights, slightly inset from the column's sides.**/
    boolean isClear(int x, int z, double bottomY, double topY);

    /**Returns true if the chunk holding the block column is loaded.  Nothing is known about unloaded columns, so they're treated as blocked.**/
    boolean isLoaded(int x, int z);

    /**Returns true if no block is in the way on the straight line between the points.**/
    boolean isLineClear(double x1, double y1, double z1, double x2, double y2, double z2);

    /**
     * Asks the world itself.  Planning asks millions of questions a plan, so the points and box each is asked with are
     * kept and set again rather than made anew; the world doesn't hold on to them.  That makes each query good for one
     * thread only, as planning is.
     */
    static ITerrainQuery of(AWrapperWorld world) {
        return new ITerrainQuery() {
            private final Point3D position = new Point3D();
            private final Point3D delta = new Point3D();
            private final Point3D noOffset = new Point3D();
            private final BoundingBox column = new BoundingBox(new Point3D(), 0.49, 0, 0.49);

            @Override
            public int getBlock(int x, int y, int z) {
                return world.getBlockSurfaceFlags(position.set(x + 0.5, y + 0.5, z + 0.5));
            }

            @Override
            public boolean isClear(int x, int z, double bottomY, double topY) {
                column.globalCenter.set(x + 0.5, (bottomY + topY) / 2D, z + 0.5);
                column.heightRadius = (topY - bottomY) / 2D;
                return !world.checkForCollisions(column, noOffset, false, false);
            }

            @Override
            public boolean isLoaded(int x, int z) {
                return world.chunkLoaded(position.set(x + 0.5, 0, z + 0.5));
            }

            @Override
            public boolean isLineClear(double x1, double y1, double z1, double x2, double y2, double z2) {
                return world.getBlockHit(position.set(x1, y1, z1), delta.set(x2 - x1, y2 - y1, z2 - z1)) == null;
            }
        };
    }
}
