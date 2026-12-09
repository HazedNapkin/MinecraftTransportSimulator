package minecrafttransportsimulator.systems.summoning;

import java.util.List;
import java.util.UUID;

import minecrafttransportsimulator.baseclasses.Point3D;
import minecrafttransportsimulator.systems.navigation.ITerrainQuery;

/**
 * The world as a {@link VehicleSummonJob} sees it: the players and vehicles in it, and keeping chunks loaded.  Everything
 * asks about blocks through {@link #getTerrain()}.
 * {@link WrapperSummonWorld} is the real one.
 *
 * @author HazedNapkin
 */
interface ISummonWorld {
    /**The player with the ID if they're in this world, or null.**/
    ISummonPlayer getPlayer(UUID playerID);

    /**Where every player touching the box between the corners is, by their feet.**/
    List<Point3D> getPlayersWithin(Point3D min, Point3D max);

    /**
     * Fills the list with the box, as {minX, minY, minZ, maxX, maxY, maxZ}, of every living thing but the player with
     * the ID, and every vehicle but the one given and what it's towing, touching the box between the corners: what that
     * vehicle should give way to driving through there.
     */
    void getObstaclesWithin(Point3D min, Point3D max, UUID callerID, ISummonVehicle driven, List<double[]> obstacles);

    /**The loaded vehicle phones know by this ID, or null if it isn't loaded.**/
    ISummonVehicle getLoadedVehicle(UUID phoneID);

    /**Where the vehicle was last saved, or null if that's not known: see {@link VehicleLocationTracker}.**/
    Point3D getLastPosition(UUID phoneID);

    /**
     * True if the vehicle isn't in this world but in another loaded one: loaded there, or last saved there.  Loads
     * nothing in the other worlds, as calls between them aren't supported.
     */
    boolean isInOtherWorld(UUID phoneID);

    /**Forgets where the vehicle was, as it's not there any more.**/
    void forgetPosition(UUID phoneID);

    /**The world's time, in ticks.**/
    long getTime();

    /**Keeps the chunk with the position in loaded for a while.  Needs calling again every so often to keep it loaded.**/
    void keepChunkLoaded(Point3D position);

    /**Asks the world about blocks, for planning and flying.  A new one each call.**/
    ITerrainQuery getTerrain();

    /**The height of the top of the world.**/
    long getMaxHeight();

    /**Furthest a vehicle may be called from, in blocks across, or 0 for no limit: the summonMaxDistance config.**/
    double getMaxCallDistance();

    /**True if summon debugging is on, which tells the player more and shows them markers.**/
    boolean isDebugEnabled();

    void logError(String message);
}
