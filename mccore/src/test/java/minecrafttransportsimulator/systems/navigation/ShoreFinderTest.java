package minecrafttransportsimulator.systems.navigation;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import java.util.List;

import org.junit.Test;

import minecrafttransportsimulator.baseclasses.Point3D;

public class ShoreFinderTest {
    private static List<ShoreFinder.Shore> find(FakeTerrain terrain, Point3D from) {
        ShoreFinder finder = new ShoreFinder(new TerrainMap(terrain), new ShoreFinder.Settings(), from);
        while (!finder.step(Long.MAX_VALUE)) {
        }
        return finder.getShores();
    }

    /**Flat ground with a lake from x = 6 on, its top level with the ground.**/
    private static FakeTerrain lake() {
        return FakeTerrain.flat(40).fillWater(6, -3, -40, 40, -1, 40);
    }

    @Test
    public void findsTheNearestBankFacingTheWater() {
        List<ShoreFinder.Shore> shores = find(lake(), new Point3D(0.5, 0, 0.5));
        assertTrue(!shores.isEmpty());
        ShoreFinder.Shore nearest = shores.get(0);
        assertEquals(5.5, nearest.point.x, 1e-9);
        assertEquals(0.5, nearest.point.z, 1e-9);
        assertEquals(0, nearest.point.y, 1e-9);
        assertEquals(90, nearest.yaw, 1e-9);
        assertEquals(5, nearest.distance);
        //The rest are spread out along the bank.
        for (int i = 1; i < shores.size(); ++i) {
            assertTrue(Math.abs(shores.get(i).point.z - 0.5) >= new ShoreFinder.Settings().spacing - 1e-9);
        }
    }

    @Test
    public void walksRoundWhatsInTheWay() {
        //A wall between the player and the lake, open past z = 10.
        FakeTerrain terrain = lake().fill(3, 0, -40, 3, 2, 10);
        ShoreFinder.Shore nearest = find(terrain, new Point3D(0.5, 0, 0.5)).get(0);
        assertTrue("beyond the wall's end, " + nearest.point, nearest.point.z > 10);
        assertTrue(nearest.distance > 15);
    }

    @Test
    public void findsWaterNoFurtherBelowTheBankThanItMayDrop() {
        //Land for x < 6, and beyond it water whose top is 2 blocks below the land's, then 3.
        FakeTerrain twoDown = new FakeTerrain().fill(-40, -1, -40, 5, -1, 40).fill(6, -4, -40, 40, -4, 40).fillWater(6, -3, -40, 40, -3, 40);
        ShoreFinder.Shore nearest = find(twoDown, new Point3D(0.5, 0, 0.5)).get(0);
        assertEquals(5.5, nearest.point.x, 1e-9);
        FakeTerrain threeDown = new FakeTerrain().fill(-40, -1, -40, 5, -1, 40).fill(6, -5, -40, 40, -5, 40).fillWater(6, -4, -40, 40, -4, 40);
        assertTrue(find(threeDown, new Point3D(0.5, 0, 0.5)).isEmpty());
    }

    @Test
    public void nothingWithoutWaterInReach() {
        //Water, but further than can be walked to.
        FakeTerrain terrain = FakeTerrain.flat(60).fillWater(40, -3, -60, 60, -1, 60);
        assertTrue(find(terrain, new Point3D(0.5, 0, 0.5)).isEmpty());
        assertTrue(find(FakeTerrain.flat(40), new Point3D(0.5, 0, 0.5)).isEmpty());
    }

    @Test
    public void someoneInTheWaterIsOnAShore() {
        List<ShoreFinder.Shore> shores = find(lake(), new Point3D(10.5, -0.5, 0.5));
        assertEquals(1, shores.size());
        assertEquals(10.5, shores.get(0).point.x, 1e-9);
        assertTrue(Double.isNaN(shores.get(0).yaw));
    }

    @Test
    public void sameShoresHoweverSliced() {
        FakeTerrain terrain = lake().fill(3, 0, -40, 3, 2, 10);
        List<ShoreFinder.Shore> whole = find(terrain, new Point3D(0.5, 0, 0.5));
        ShoreFinder sliced = new ShoreFinder(new TerrainMap(terrain), new ShoreFinder.Settings(), new Point3D(0.5, 0, 0.5));
        int slices = 0;
        while (!sliced.step(0)) {
            ++slices;
        }
        assertTrue(slices > 1);
        assertEquals(whole.size(), sliced.getShores().size());
        for (int i = 0; i < whole.size(); ++i) {
            assertTrue(whole.get(i).point.isDistanceToCloserThan(sliced.getShores().get(i).point, 1e-9));
            assertEquals(whole.get(i).yaw, sliced.getShores().get(i).yaw, 1e-9);
        }
    }
}
