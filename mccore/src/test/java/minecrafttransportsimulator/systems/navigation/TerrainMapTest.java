package minecrafttransportsimulator.systems.navigation;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import minecrafttransportsimulator.mcinterface.AWrapperWorld;

public class TerrainMapTest {
    @Test
    public void flatGroundIsASurface() {
        TerrainMap map = new TerrainMap(FakeTerrain.flat(4));
        assertTrue(map.isSurface(0, 0, 0, 2));
        assertFalse(map.isSurface(0, 1, 0, 2));
        assertFalse(map.isSurface(0, -1, 0, 2));
    }

    @Test
    public void needsHeadroomAndNoLiquid() {
        FakeTerrain terrain = FakeTerrain.flat(4).fill(1, 2, 0, 1, 2, 0).addLiquid(2, 0, 0);
        TerrainMap map = new TerrainMap(terrain);
        //A block 2 up leaves room for something 2 high but not 3.
        assertTrue(map.isSurface(1, 0, 0, 2));
        assertFalse(map.isSurface(1, 0, 0, 3));
        assertFalse(map.isSurface(2, 0, 0, 2));
    }

    @Test
    public void bridgeGivesTwoSurfaces() {
        //A bridge deck at y = 4, with its top making a surface at 5 over the road at 0.
        TerrainMap map = new TerrainMap(FakeTerrain.flat(4).fill(-4, 4, 0, 4, 4, 0));
        assertTrue(map.isSurface(0, 0, 0, 3));
        assertTrue(map.isSurface(0, 5, 0, 3));
        assertEquals(0, map.findSurface(0, 0, 1, 1, 2, 3));
        assertEquals(5, map.findSurface(0, 0, 4, 1, 2, 3));
    }

    @Test
    public void findSurfacePrefersNearestThenHigher() {
        //A step up at x = 1.
        TerrainMap map = new TerrainMap(FakeTerrain.flat(4).fill(1, 0, -4, 4, 0, 4));
        assertEquals(1, map.findSurface(1, 0, 0, 1, 2, 2));
        assertEquals(TerrainMap.NO_SURFACE, map.findSurface(1, 0, 0, 0, 2, 2));
        assertEquals(0, map.findSurface(0, 0, 1, 1, 2, 2));
    }

    @Test
    public void nearlyFullBlocksAreSolidOnTop() {
        //A dirt path a sixteenth short of full in the ground at x = 1, and a block three quarters high at x = 2.
        FakeTerrain terrain = FakeTerrain.flat(4).fillPartial(1, -1, 0, 1, -1, 0, 15).fillPartial(2, -1, 0, 2, -1, 0, 12);
        TerrainMap map = new TerrainMap(terrain);
        assertTrue(map.isSurface(1, 0, 0, 2));
        assertFalse(map.isSurface(2, 0, 0, 2));
        assertFalse(map.isSurface(2, -1, 0, 2));
    }

    @Test
    public void bottomSlabIsGroundInItsOwnBlock() {
        //A bottom slab at y = 0 with nothing under it, and one on the ground.
        FakeTerrain terrain = new FakeTerrain().fillPartial(0, 0, 0, 0, 0, 0, 8).fill(1, -1, 0, 1, -1, 0).fillPartial(1, 0, 0, 1, 0, 0, 8);
        TerrainMap map = new TerrainMap(terrain);
        assertTrue(map.isGround(0, 0, 0));
        assertTrue(map.isSurface(0, 0, 0, 2));
        assertFalse(map.isSurface(0, 1, 0, 2));
        assertTrue(map.isSurface(1, 0, 0, 2));
        assertFalse(map.isSurface(1, 1, 0, 2));
        assertEquals(0, map.findSurface(0, 0, 1, 1, 2, 2));
    }

    @Test
    public void partialTopsAreWholeAndLowOrNearlyFull() {
        assertEquals(AWrapperWorld.BLOCK_SOLID_TOP, AWrapperWorld.getPartialTopFlags(0, 0, 0, 1, 15 / 16D, 1));
        assertEquals(AWrapperWorld.BLOCK_LOW_TOP, AWrapperWorld.getPartialTopFlags(0, 0, 0, 1, 0.5, 1));
        assertEquals(0, AWrapperWorld.getPartialTopFlags(0, 0, 0, 1, 0.75, 1));
        //Not whole across, like a step of stairs or a pressure plate, and not from the bottom, like a top slab's underside.
        assertEquals(0, AWrapperWorld.getPartialTopFlags(0, 0, 0.5, 1, 15 / 16D, 1));
        assertEquals(0, AWrapperWorld.getPartialTopFlags(1 / 16D, 0, 1 / 16D, 15 / 16D, 1 / 16D, 15 / 16D));
        assertEquals(0, AWrapperWorld.getPartialTopFlags(0, 0.5, 0, 1, 1, 1));
    }

    @Test
    public void restingHeightAllowsForNearlyFullBlocks() {
        assertEquals(0, TerrainMap.getRestingY(0));
        assertEquals(0, TerrainMap.getRestingY(-1 / 16D));
        assertEquals(0, TerrainMap.getRestingY(0.5));
        assertEquals(-1, TerrainMap.getRestingY(-0.25));
    }
}
