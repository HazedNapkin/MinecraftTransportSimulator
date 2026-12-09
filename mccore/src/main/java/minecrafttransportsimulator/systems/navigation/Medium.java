package minecrafttransportsimulator.systems.navigation;

/**
 * What a vehicle can drive on: the ground, the top of water, or both.  It's what {@link TerrainMap} counts as a
 * surface, and comes from the vehicle's parts: see {@link IDrivenVehicle#getMedium()}.
 *
 * @author HazedNapkin
 */
public enum Medium {
    /**Solid ground only, with liquid in the way, as nearly every vehicle.**/
    LAND(true, false),
    /**The top of water only, as a boat: on land it's aground.**/
    WATER(false, true),
    /**Both, as an amphibious vehicle.**/
    AMPHIBIOUS(true, true);

    /**True if it can drive on solid ground.**/
    public final boolean onLand;
    /**True if it can drive on the top of water.**/
    public final boolean onWater;

    Medium(boolean onLand, boolean onWater) {
        this.onLand = onLand;
        this.onWater = onWater;
    }

    /**The medium of a vehicle that drives on land if onLand is set, and on water if onWater is.  One that does neither is put down as a land vehicle.**/
    public static Medium of(boolean onLand, boolean onWater) {
        if (onWater) {
            return onLand ? AMPHIBIOUS : WATER;
        }
        return LAND;
    }
}
