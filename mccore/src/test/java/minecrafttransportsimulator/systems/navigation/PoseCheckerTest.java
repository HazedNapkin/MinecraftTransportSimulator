package minecrafttransportsimulator.systems.navigation;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import minecrafttransportsimulator.baseclasses.RotationMatrix;

public class PoseCheckerTest {
    /**Height the aircraft comes down from, with its origin this high above the ground at y = 0.**/
    private static final double FROM_Y = 20;

    private static PoseChecker checker(FakeTerrain terrain) {
        return new PoseChecker(new TerrainMap(terrain), TestShapes.car());
    }

    @Test
    public void onlyAVehicleThatClimbsHasAWheelUpOnAStep() {
        //A step a block high under the car's front left wheel, and nothing else in the way.
        FakeTerrain terrain = FakeTerrain.flat(30).fill(1, 0, 1, 1, 0, 2);
        PoseChecker checker = checker(terrain);
        assertTrue(checker.canDrive(0.5, 0, 0.5, 0));
        checker.setMaxUp(0);
        assertFalse(checker.canDrive(0.5, 0, 0.5, 0));
        assertTrue(checker.canDrive(-5.5, 0, 0.5, 0));
        checker.setMaxUp(1);
        assertTrue(checker.canDrive(0.5, 0, 0.5, 0));
    }

    @Test
    public void eachMediumParksAndDrivesOnlyOnItsOwn() {
        //A lake for x >= 3, its top level with the ground.
        FakeTerrain terrain = FakeTerrain.flat(30).fillWater(3, -2, -30, 30, -1, 30);
        PoseChecker land = checker(terrain);
        PoseChecker boat = new PoseChecker(new TerrainMap(terrain, Medium.WATER), TestShapes.car());
        PoseChecker both = new PoseChecker(new TerrainMap(terrain, Medium.AMPHIBIOUS), TestShapes.car());
        assertTrue(land.canPark(-5.5, 0, 0.5, 0));
        assertFalse(land.canPark(10.5, 0, 0.5, 0));
        assertFalse(land.canDrive(10.5, 0, 0.5, 0));
        assertFalse(boat.canPark(-5.5, 0, 0.5, 0));
        assertTrue(boat.canPark(10.5, 0, 0.5, 0));
        assertTrue(boat.canDrive(10.5, 0, 0.5, 0));
        //Half on the bank and half in the water: aground for a boat, fine for an amphibious vehicle to drive.
        assertFalse(boat.canDrive(3.0, 0, 0.5, 90));
        assertTrue(both.canDrive(3.0, 0, 0.5, 90));
        assertTrue(both.canPark(-5.5, 0, 0.5, 0));
        assertTrue(both.canPark(10.5, 0, 0.5, 0));
    }

    @Test
    public void landsAsItWouldLikeOnOpenGround() {
        double[] yaw = checker(FakeTerrain.flat(30)).findLandingYaw(0.5, 0, 0.5, 30, 0, FROM_Y);
        assertEquals(30, yaw[0], 1e-9);
        assertEquals(1, yaw[1], 0);
    }

    @Test
    public void turnsToFitBetweenThings() {
        //Pillars either side of the spot along x, so the 4 long car only fits lengthways along z.
        FakeTerrain terrain = FakeTerrain.flat(30).fill(-2, 0, 0, -2, 8, 0).fill(3, 0, 0, 3, 8, 0);
        PoseChecker checker = checker(terrain);
        assertFalse(checker.canLand(0.5, 0, 0.5, 90, FROM_Y));
        assertTrue(checker.canLand(0.5, 0, 0.5, 0, FROM_Y));
        //It'd like to face +X, but can only land facing along z.  Turning there from +X on the way down would hit
        //the pillars, so it has to finish turning first.
        double[] yaw = checker.findLandingYaw(0.5, 0, 0.5, 90, 90, FROM_Y);
        assertEquals(0, Math.abs(RotationMatrix.clampAngle(yaw[0])) % 180, 1e-9);
        assertEquals(0, yaw[1], 0);
        //Already facing along z, it can come straight down.
        assertEquals(1, checker.findLandingYaw(0.5, 0, 0.5, 0, 0, FROM_Y)[1], 0);
    }

    @Test
    public void wontLandHalfOffALedge() {
        //Ground only for z < 1, so a car facing +Z centered at z = 0.5 has its front wheels over a drop.
        FakeTerrain terrain = new FakeTerrain().fill(-30, -1, -30, 30, -1, 0);
        PoseChecker checker = checker(terrain);
        assertFalse(checker.canLand(0.5, 0, 0.5, 0, FROM_Y));
        //Whichever way it faces, some wheel is over the drop.
        assertNull(checker.findLandingYaw(0.5, 0, 0.5, 0, 0, FROM_Y));
    }

    @Test
    public void landsOnADeckOfSlabsOverADrop() {
        //A deck of bottom slabs at y = 0 with nothing under it for 5 blocks, and one on the ground at y = 0.
        FakeTerrain deck = new FakeTerrain().fill(-30, -6, -30, 30, -6, 30).fillPartial(-30, 0, -30, 30, 0, 30, 8);
        assertTrue(checker(deck).canLand(0.5, 0, 0.5, 0, FROM_Y));
        FakeTerrain onGround = FakeTerrain.flat(30).fillPartial(-30, 0, -30, 30, 0, 30, 8);
        assertTrue(checker(onGround).canLand(0.5, 0, 0.5, 0, FROM_Y));
        //Never through slabs to the ground under them.
        FakeTerrain low = new FakeTerrain().fill(-30, -2, -30, 30, -2, 30).fillPartial(-30, 0, -30, 30, 0, 30, 8);
        assertFalse(checker(low).canLand(0.5, -1, 0.5, 0, FROM_Y));
    }

    @Test
    public void wontLandUnderARoof() {
        FakeTerrain terrain = FakeTerrain.flat(30).fill(-5, 6, -5, 5, 6, 5);
        assertNull(checker(terrain).findLandingYaw(0.5, 0, 0.5, 0, 0, FROM_Y));
    }
}
