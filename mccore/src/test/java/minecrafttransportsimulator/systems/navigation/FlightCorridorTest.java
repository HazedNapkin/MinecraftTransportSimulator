package minecrafttransportsimulator.systems.navigation;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/**
 * Checks {@link FlightCorridor} finds the height that clears everything along the way, however it's sliced.
 *
 * @author HazedNapkin
 */
public class FlightCorridorTest {
    private static final double BAND = 12;
    private static final double CEILING = FakeTerrain.MAX_Y + 1;

    private static double scan(FakeTerrain terrain, double radius, int stride, double... points) {
        FlightCorridor corridor = new FlightCorridor(new TerrainMap(terrain), 0, CEILING, BAND, radius, stride, points);
        corridor.finish();
        return corridor.getFloor();
    }

    @Test
    public void openGroundStaysAtTheStart() {
        assertEquals(0, scan(FakeTerrain.flat(60), 3, 1, 0, 0, 0, 40), 0);
    }

    @Test
    public void thinTowerAnywhereAlongTheWayIsCleared() {
        //A pole one block across, halfway along a long leg, and one just off it within the radius.
        assertEquals(21, scan(FakeTerrain.flat(60).fill(0, 0, 30, 0, 20, 30), 3, 1, 0.5, 0.5, 0.5, 50.5), 0);
        assertEquals(16, scan(FakeTerrain.flat(60).fill(3, 0, 20, 3, 15, 20), 3, 1, 0.5, 0.5, 0.5, 50.5), 0);
        //Further off than the radius, it's no matter.
        assertEquals(0, scan(FakeTerrain.flat(60).fill(6, 0, 20, 6, 15, 20), 3, 1, 0.5, 0.5, 0.5, 50.5), 0);
    }

    @Test
    public void towerAsWideAsTheStrideIsNeverMissed() {
        for (int x = -3; x <= 3; ++x) {
            for (int z = 10; z <= 13; ++z) {
                FakeTerrain terrain = FakeTerrain.flat(60).fill(x, 0, z, x + 1, 10, z + 1);
                assertEquals("tower at " + x + "," + z, 11, scan(terrain, 3, 2, 0.5, 0.5, 0.5, 30.5), 0);
            }
        }
    }

    @Test
    public void everyLegIsChecked() {
        //A tower on the second leg only.
        FakeTerrain terrain = FakeTerrain.flat(60).fill(30, 0, 30, 31, 8, 31);
        assertEquals(9, scan(terrain, 2, 1, 0.5, 0.5, 0.5, 30.5, 30.5, 30.5), 0);
    }

    @Test
    public void overhangAboveAColumnCheckedEarlierIsFoundOnAnotherPass() {
        //A ledge over the start, out of reach of the band until a tower further on raises the floor.
        FakeTerrain terrain = FakeTerrain.flat(60).fill(0, 20, 0, 0, 20, 0).fill(0, 0, 20, 0, 10, 20);
        assertEquals(21, scan(terrain, 1, 1, 0.5, 0.5, 0.5, 20.5), 0);
    }

    @Test
    public void sameAnswerHoweverItsSliced() {
        FakeTerrain terrain = FakeTerrain.flat(60).fill(2, 0, 12, 3, 14, 13).fill(-4, 0, 25, -2, 9, 30).fill(0, 22, 0, 1, 22, 1);
        double whole = scan(terrain, 3, 1, 0.5, 0.5, 5.5, 40.5);
        CountingTerrain counter = new CountingTerrain(terrain);
        FlightCorridor corridor = new FlightCorridor(new TerrainMap(counter), 0, CEILING, BAND, 3, 1, 0.5, 0.5, 5.5, 40.5);
        int steps = 0;
        while (!corridor.step(0)) {
            ++steps;
        }
        assertEquals(whole, corridor.getFloor(), 0);
        assertTrue("sliced into " + steps, steps > 100);
        //Each column is asked about once a pass at most, and again only after the floor's risen.
        assertTrue("world calls " + counter.getWorldCalls() + " for " + corridor.getColumnsChecked() + " columns", counter.getWorldCalls() < corridor.getColumnsChecked() + 40);
    }

    @Test
    public void legClearAtAHeight() {
        TerrainMap terrain = new TerrainMap(FakeTerrain.flat(60).fill(0, 0, 10, 0, 12, 10));
        assertFalse(FlightCorridor.isLegClear(terrain, 0.5, 0.5, 0.5, 20.5, 2, 1, 10, 12));
        assertTrue(FlightCorridor.isLegClear(terrain, 0.5, 0.5, 0.5, 20.5, 2, 1, 13, 15));
        assertTrue(FlightCorridor.isLegClear(terrain, 8.5, 0.5, 8.5, 20.5, 2, 1, 10, 12));
    }
}
