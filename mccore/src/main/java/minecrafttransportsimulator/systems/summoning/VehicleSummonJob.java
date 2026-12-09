package minecrafttransportsimulator.systems.summoning;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.UUID;

import minecrafttransportsimulator.baseclasses.Point3D;
import minecrafttransportsimulator.baseclasses.RotationMatrix;
import minecrafttransportsimulator.entities.instances.EntityVehicleF_Physics;
import minecrafttransportsimulator.systems.LanguageSystem.LanguageEntry;
import minecrafttransportsimulator.systems.LanguageSystem;
import minecrafttransportsimulator.systems.navigation.DriveControls;
import minecrafttransportsimulator.systems.navigation.DriveMemory;
import minecrafttransportsimulator.systems.navigation.FlightAutopilot;
import minecrafttransportsimulator.systems.navigation.FlightCorridor;
import minecrafttransportsimulator.systems.navigation.GiveWay;
import minecrafttransportsimulator.systems.navigation.Medium;
import minecrafttransportsimulator.systems.navigation.PathTracker;
import minecrafttransportsimulator.systems.navigation.PoseChecker;
import minecrafttransportsimulator.systems.navigation.Route;
import minecrafttransportsimulator.systems.navigation.RouteGoal;
import minecrafttransportsimulator.systems.navigation.SpeedProfile;
import minecrafttransportsimulator.systems.navigation.TerrainMap;
import minecrafttransportsimulator.systems.navigation.Trailer;
import minecrafttransportsimulator.systems.navigation.VehicleDebugMarkers;
import minecrafttransportsimulator.systems.navigation.VehicleKinematics;
import minecrafttransportsimulator.systems.navigation.VehicleShape;

/**
 * One vehicle answering one phone call.  Runs on the server, one step per tick.
 * <p>
 * Ground vehicles: find (force-loading the chunk if needed), plan a route in to the player with a {@link RoutePlanner},
 * from somewhere hidden about the vehicle's summonDistance blocks away, teleport there and drive in with the real
 * controls, following the route's curves and slowing for its turns, steps and the end.  A vehicle that's already
 * nearby drives over from where it is.  If no route exists, teleport to where it would have pulled up.  If there's no
 * room by the player, teleport to the nearest place further out it fits.  If stuck, re-plan once, then teleport to
 * wherever by the player it fits then.
 * <p>
 * Aircraft that fly in (see {@link VehiclePhone#canFlyIn}): teleport in above the buildings, fly over the
 * player, and land straight down in the first clear spot within {@link #LANDING_RADIUS} blocks, trying in front
 * of the player first, then the sides, then behind.  If there's nowhere to land, the summon flight holds it above
 * the player until a player gets in.  Other aircraft are teleported straight onto the ground near the player.
 * <p>
 * Wherever a vehicle ends up by the player, it has the side its summonArrivalAngle says towards them.
 * <p>
 * A ground vehicle on land called from afar brings the one vehicle it tows, if it tows one that tows nothing itself:
 * planned with room for both and turns the trailer follows cleanly (see {@link RoutePlanner}), and teleported with it,
 * the two hitching themselves together again before it sets off.  If there's no room for both by the player, it comes
 * alone.  Anything else it's towing is left where it was, unhitched and parked, and the player told.  A vehicle that's
 * being towed doesn't come.
 * <p>
 * It works on the vehicle, world and player only through {@link ISummonVehicle}, {@link ISummonWorld} and
 * {@link ISummonPlayer}, so it can be tested with made-up ones.
 *
 * @author HazedNapkin
 */
final class VehicleSummonJob {
    private static final int DEFAULT_SUMMON_DISTANCE = 30;
    private static final int LOAD_TIMEOUT = 200;
    /**How often to renew the chunk loading for a vehicle we're waking up, in ticks.**/
    private static final int CHUNK_LOAD_INTERVAL = 20;
    /**
     * How much further out than its arrival gap a vehicle that's put by the player rather than driving in may go to
     * find somewhere it fits, in blocks: aircraft that don't fly in, and anything with no room right by the player.
     */
    private static final double PLACEMENT_MAX_EXTRA_GAP = 16;
    /**Speed to drive in at, in km/h, if the vehicle doesn't set its own summonSpeed.**/
    static final double DEFAULT_SUMMON_SPEED = 30;
    /**
     * Speed routes plan their turns for, in m/s.  Vehicles steer less the faster they go, so the
     * drive slows to this before turns to make them as tight as planned.
     */
    static final double TURN_SPEED = 3;
    /**How much wider than the vehicle's tightest turn the route's turns are, to leave room for steering error.**/
    static final double TURN_RADIUS_MARGIN = 1.25;
    /**The least to drive at short of the end, in m/s.**/
    static final double MIN_SPEED = 1;
    /**How hard the drive plans to brake, in m/s per second, so it slows smoothly to a stop at the end.**/
    static final double BRAKING = 2.5;
    /**
     * How hard the first drive of a kind of boat plans to brake, in m/s per second.  MTS slows a boat on water by drag
     * and a little for each box in the water, which is weaker than wheels, so it plans to start stopping sooner, until
     * what the drives learn of how it really stops takes over, as for any vehicle.
     */
    static final double BRAKING_ON_WATER = 1.0;
    /**
     * If set, a vehicle placed to drive in is placed already moving at the speed planned for where it sets off, so it
     * rolls in rather than pulling away from a standstill.
     */
    private static final boolean SPAWN_MOVING = true;
    /**
     * If set, a vehicle that sets off from where it is may back up, out of where it's nosed in or in a three-point
     * turn, if it can't drive out forward.
     */
    private static final boolean REVERSE_ENABLED = true;
    /**
     * If set, a vehicle that skid steers may turn on the spot where that saves a lot of driving: to face the way out
     * where it sets off, to line up with where it pulls up, or in place of a three-point turn.
     */
    private static final boolean PIVOT_ENABLED = true;
    /**How fast MTS turns a skid steering vehicle on the spot at full lock, in degrees a second: a twentieth of the steering angle a tick.**/
    private static final double PIVOT_RATE = EntityVehicleF_Physics.MAX_RUDDER_ANGLE / 20 * 20;
    /**Extra time allowed for each change of direction, for stopping, shifting and setting off, in seconds.**/
    private static final double DIRECTION_CHANGE_SECONDS = 4;
    private static final int STUCK_CHECK_INTERVAL = 100;
    /**How many ticks into the drive debug markers are first sent, once clients have the vehicle, and how often after.**/
    private static final int DEBUG_SEND_DELAY = 5;
    private static final int DEBUG_RESEND_INTERVAL = 100;
    /**
     * Longest a vehicle may take to drive in before it's brought straight to the player instead, in ticks.
     * Routes too long to drive in this time at {@link #TURN_SPEED} get longer: see {@link #getDriveTimeout()}.
     */
    private static final int MIN_DRIVE_TIMEOUT = 20 * 30;
    /**Extra time allowed on long routes for starting the engine and slowing down at the end, in seconds.**/
    private static final double DRIVE_TIMEOUT_MARGIN = 10;
    /**
     * Half the width of a player and their height, in blocks, for looking out for the caller in the vehicle's way.
     * Routes keep this far off the player, so it's only them walking into its way that stops it: see {@link GiveWay}.
     */
    private static final double PLAYER_RADIUS = 0.3;
    private static final double PLAYER_HEIGHT = 1.8;
    /**
     * How often the drive asks the world what's on the road ahead besides the caller, like other players, animals and
     * vehicles, in ticks: a world lookup each time, so not every tick.  In between it goes by what it last found, which
     * at most moves a block or so meanwhile, well inside the lookahead's margin.
     */
    static final int OBSTACLE_CHECK_INTERVAL = 5;
    /**
     * Which tick of their intervals the drive's checks fall on: what's in the way on the first tick of the drive and
     * every 5 after, whether the caller has moved halfway through each half second, and the route ahead on the last
     * tick of each second, so no two of them fall on the same tick.
     */
    private static final int OBSTACLE_CHECK_TICK = 1;
    private static final int FOLLOW_CHECK_TICK = 5;
    private static final int RECHECK_TICK = 0;
    /**How near anything other than the caller the vehicle may come across the ground, in blocks, before it gives way.**/
    private static final double OBSTACLE_MARGIN = 0.25;
    /**
     * Longest it waits for anything other than the caller to get out of its way on one route, in ticks, before it counts
     * as stuck: a parked vehicle or a mob that won't move isn't going to, and planning again or bringing it straight to
     * the player is better than waiting as long as for the caller.
     */
    private static final int MAX_OBSTACLE_WAIT = 20 * 10;
    /**
     * How often the drive checks the route ahead still fits, as blocks may have been put on it since it was planned, in
     * ticks.  It looks as far ahead as it goes by the next check, plus where a way round would set off from and what it
     * takes to stop.  It checks every other pose, a block apart, as nothing a vehicle can't drive through fits between
     * two of those, and at most so many, which at 30 km/h is as far as it looks.
     */
    static final int RECHECK_INTERVAL = 20;
    private static final int RECHECK_STRIDE = 2;
    private static final int MAX_RECHECK_POSES = 32;
    /**How much further than it takes to stop it starts stopping short of a block found in its way, in blocks.**/
    private static final double BLOCKED_LOOKAHEAD_MARGIN = 4;
    /**
     * How often the drive checks whether the caller has walked off from where it's headed, in ticks, and how far they
     * must have gone for it to plan again to where they are now, in blocks, or its arrival gap if that's more.
     */
    private static final int FOLLOW_CHECK_INTERVAL = 10;
    static final double FOLLOW_MIN_MOVE = 4;
    /**
     * The least time between two plans to follow the caller, in ticks, and the most in one call, so a player who keeps
     * moving can't keep the planner busy: each plan is a nearby vehicle's, 4 to 40 ms of searching.
     */
    private static final int FOLLOW_MIN_INTERVAL = 40;
    static final int MAX_FOLLOWS = 6;
    /**
     * How far ahead along its route the vehicle sets off along a plan to follow the caller from: this many seconds at
     * the speed it's going, in blocks, and never less than the least.  It drives on meanwhile, so it must still be short
     * of there when the plan's done: that takes a few ticks at 10 ms of searching a tick.
     */
    static final double FOLLOW_LEAD_TIME = 1.5;
    static final double FOLLOW_MIN_LEAD = 3;
    /**How much of the route must be left past there for following the caller to be worth planning, in blocks.**/
    static final double FOLLOW_MIN_LEFT = 8;
    /**How far short of where the plan sets off from the vehicle must still be to join it on, in blocks.**/
    private static final double FOLLOW_MIN_JOIN = 1;
    /**How far from the player a vehicle pulls up unless its summonArrivalGap says otherwise, in blocks.**/
    private static final double DEFAULT_ARRIVAL_GAP = new ArrivalPlanner.Settings().gap;
    private static final int LANDING_RADIUS = 20;
    /**
     * Longest an aircraft may spend flying in before it's put on the ground in front of the player instead, in ticks.
     * A normal flight takes 10 to 20 seconds, or around 40 when descending past tall buildings.
     */
    private static final int FLIGHT_TIMEOUT = 20 * 90;
    private static final double CRUISE_CLEARANCE = 10;
    /**
     * How much wider each side than the aircraft the way it flies is checked for things in the way, in blocks, for it
     * straying off the straight line and the player moving a little while it comes.
     */
    private static final double CORRIDOR_MARGIN = 2;
    /**
     * Furthest apart the columns checked along the way it flies may be, in blocks.  They're never further apart than the
     * aircraft is wide, and at most this, so nothing two blocks across can stand unseen between them.
     */
    private static final int MAX_CORRIDOR_STRIDE = 2;
    /**
     * How many of the block columns round the player, theirs included, must have something overhead for them to be
     * under a roof, which a fly-in can't reach: more than one, so a lone block overhead doesn't count.
     */
    private static final int INDOORS_MIN_COVERED = 2;
    /**How far down from cruise height to look for the ground to land on, in blocks.**/
    private static final int LANDING_SEARCH_DEPTH = 128;
    private static final double FLY_SPEED = 1.0;
    private static final double DESCEND_SPEED = 0.2;
    /**How far below the ground the descent aims, so it reaches the ground at a steady rate.**/
    private static final double LANDING_OVERSHOOT = 1.0;
    /**
     * How high above the ground the origin waits while an aircraft finishes turning to its landing heading,
     * in blocks, so it never touches down crooked.
     */
    private static final double LANDING_TURN_HOLD = 2;
    /**
     * How often a flight checks it's getting closer to where it's headed, in ticks, how much closer it must have got
     * since the last check, in blocks, and how near it may be without counting, as it eases in or turns there.
     */
    private static final int FLIGHT_PROGRESS_INTERVAL = 60;
    private static final double FLIGHT_MIN_PROGRESS = 1;
    private static final double FLIGHT_NEAR_TARGET = 1.5;
    /**How much higher a flight that's stopped getting anywhere climbs to try again, in blocks: the cruise clearance again.**/
    private static final double FLIGHT_RETRY_CLIMB = CRUISE_CLEARANCE;
    /**Ticks to keep pressing down after first touching the ground.**/
    private static final int SETTLE_TICKS = 10;
    /**
     * How far above a player's head an aircraft waits for them to move out from under where it's landing, in blocks,
     * and how long they must be out from under it before it carries on down, in ticks.
     */
    private static final double PLAYER_HEAD_CLEARANCE = 2;
    private static final int PLAYER_CLEAR_TICKS = 10;
    /**
     * Longest to wait for a vehicle and the trailer teleported with it to hitch together again, in ticks.  MTS tries
     * once a second from a second after they're spawned and gives up after 5, so this is a second past that.
     */
    private static final int HITCH_TIMEOUT = 20 * 6;

    /**What drives have learnt of how each kind of vehicle brakes and coasts, for planning how hard the next drive of the kind brakes.**/
    private static final DriveMemory driveMemory = new DriveMemory();

    /**The steps of a call.  Package-private for tests.**/
    enum Phase {
        LOCATE,
        FIND_SPOT,
        PLAN_GROUND,
        REPLAN,
        TELEPORT_SPAWN,
        HITCH,
        DRIVE,
        PLAN_FLIGHT,
        CLIMB,
        FLY_TO_PLAYER,
        FIND_LANDING,
        FLY_TO_LANDING,
        DESCEND
    }

    /**What a spot search near the player is for, which says what to do with what it finds.**/
    private enum SpotPurpose {
        /**Where a ground vehicle is teleported when it can't drive in.**/
        FALLBACK,
        /**Where an aircraft that can't fly in is teleported.**/
        AIRCRAFT,
        /**Where an aircraft that took too long flying in is teleported.**/
        FLIGHT_TIMEOUT,
        /**Where a ground vehicle that got stuck driving in is teleported, found again then, as the player may have moved.**/
        STUCK
    }

    final UUID vehicleID;
    final ISummonWorld world;
    final UUID playerID;
    final String name;
    /**The server tick this call started on, so the manager can refund its cooldown if it's refused straight away.**/
    long callTick;
    private Phase phase = Phase.LOCATE;
    private int phaseTicks;
    /**How long this tick's searches may take, in nanoseconds, as shared out by {@link VehicleSummonManager}.**/
    private long tickTime;
    private boolean cancelled;
    /**True if the call was refused during locate before planning or moving anything.**/
    private boolean refused;

    private ISummonVehicle vehicle;
    /**What kind of vehicle it is, for what drives remember of it, once it's been found.**/
    private String kind;
    private VehicleShape shape;
    /**What it drives on, once it's been found: land, water or both.  Aircraft are put on land.**/
    private Medium medium = Medium.LAND;
    private Point3D forcedChunk;
    /**True when the vehicle was already loaded and in driving range, so it must never be teleported.**/
    private boolean driveOnly;

    //Teleporting is remove now, spawn next tick, so the old entity is fully gone first.
    private ISummonVehicle.Saved teleportData;
    private Phase afterTeleport;
    private LanguageEntry afterTeleportMessage;
    /**What to tell the player once it's been teleported without what it was towing, or null if it wasn't.**/
    private LanguageEntry leftTowedMessage;

    //Towing.
    /**What the vehicle tows, if it's bringing it, else null.**/
    private Trailer trailer;
    /**The vehicle with the trailer lined up behind it, or the vehicle alone if it's not bringing one: what has to fit where it stands still.**/
    private VehicleShape placeShape;
    /**Why what it tows would be left behind if it's teleported, or null if it'd be brought or there's nothing.**/
    private LanguageEntry leaveTowedReason;
    /**True while the vehicle and the trailer teleported with it are to be hitched together again.**/
    private boolean hitching;

    //Ground planning.
    /**Where the player was, and the way they were looking, when planning started.  Spots are ranked from in front of them.**/
    private Point3D planCenter;
    private double frontAngle;
    /**Finds where to put a vehicle by the player that doesn't drive in, and what for, and round where.**/
    private ArrivalSearch placementSearch;
    private SpotPurpose spotPurpose;
    private Point3D spotCenter;
    private VehicleKinematics kinematics;
    private RoutePlanner planner;
    /**Where the vehicle is brought if it can't drive in: the best place by the player it fits, or null if it fits nowhere.**/
    private RouteGoal fallbackGoal;
    /**
     * Markers showing the plan being driven, if summon debugging is on, else null.  They're sent a few ticks into the
     * drive and every so often after: sent as a placed vehicle is spawned, clients don't have it yet and drop them.
     */
    private List<VehicleDebugMarkers.Marker> planMarkers;

    //Driving.
    private Route route;
    /**The speeds planned along the route, and what steers the vehicle along it.**/
    private SpeedProfile profile;
    private PathTracker tracker;
    /**Has the vehicle wait for the caller if they're in its way, and for anything else, made afresh for each route.**/
    private GiveWay giveWay;
    private GiveWay giveWayToOthers;
    /**What else was on the road ahead when the drive last looked, as {minX, minY, minZ, maxX, maxY, maxZ}.**/
    private final List<double[]> obstacles = new ArrayList<>();
    /**What the driver does with the controls each tick, made afresh for each route: see {@link DriveControls}.**/
    private DriveControls driver;
    /**How hard the route being driven was planned to brake, in m/s per second: see {@link #getPlannedBraking()}.**/
    private double plannedBraking = BRAKING;
    /**How the drive's going, kept if summon debugging is on, else null.**/
    private SummonDriveReport driveReport;
    /**The speed to place the vehicle at the start of the route moving at, in m/s, if it's placed there.**/
    private double spawnSpeed;
    private Point3D lastProgressPosition;
    /**The tick of the drive it last changed direction at, as stopping to doesn't mean it's stuck.**/
    private int directionChangeTick;
    private int replans;
    /**How long the current route may take to drive, in ticks.**/
    private int driveTimeout;
    /**Where along the route the vehicle was last tick, in blocks from its start, the rudder input it was last set to, and whether it was waiting.**/
    private double lastAlong;
    private double lastRudder;
    private boolean lastWaiting;

    /**How far along the route the vehicle can get, in blocks from its start, before a block put in its way since it was planned, or -1 if nothing's been.**/
    private double terrainBlockedAt = -1;
    /**How many times the route ahead has been checked, and found to have a block in the way, for tests.**/
    private int rechecks;
    private int rechecksBlocked;

    //Following the caller.
    /**Plans the way to where the caller's moved to while the vehicle drives on, or null.**/
    private RoutePlanner followPlanner;
    /**The pose on the route the plan sets off from, and where the caller was, and the way they were looking, when it started.**/
    private int followStart;
    private Point3D followCenter;
    private double followFrontAngle;
    /**How many plans to follow the caller this call has started, and the world time the last one started at.**/
    private int follows;
    private long lastFollowTime;

    //Flying.
    /**Works out the height to fly at to clear everything on the way, a slice at a time, and where it's to be placed if it's placed.**/
    private FlightCorridor corridor;
    private Point3D flightSpawn;
    private double cruiseY;
    /**Where the flight's headed now, and how far off it was when the progress check last started counting, and for how long.**/
    private Point3D flightTarget;
    private double flightProgressDistance;
    private int flightProgressTicks;
    /**True once the flight has climbed to try again after getting nowhere.**/
    private boolean flightRetried;
    private final List<Point3D> landingCandidates = new ArrayList<>();
    private int landingIndex;
    /**Checks where an aircraft can land, and where it's landing, facing the yaw.**/
    private PoseChecker landingChecker;
    private Point3D landingSpot;
    private double landingYaw;
    /**True if the aircraft can turn to its landing heading as it comes down, rather than having to finish turning first.**/
    private boolean landingTurnsOnWayDown;
    /**True while the descent is held just above the ground for the aircraft to finish turning.**/
    private boolean descentHeld;
    /**True while the descent is held above a player or obstacle under where it's landing, and how long it's been clear.**/
    private boolean waitingForPlayer;
    private int playerClearTicks;
    /**Reusable footprint buffers for checking whether anything is under the landing spot without allocating every tick.**/
    private final VehicleShape.Columns landingFacing = new VehicleShape.Columns();
    private final VehicleShape.Columns landingTarget = new VehicleShape.Columns();
    private double lastDescentHeight = Double.MAX_VALUE;
    /**How long the summon flight has been flying the aircraft in, in ticks, and whether it's given up, out of time or blocked.**/
    private int flightTicks;
    private boolean flightTimedOut;
    private int settleTicks;

    VehicleSummonJob(ISummonWorld world, UUID playerID, UUID vehicleID, String name) {
        this.world = world;
        this.playerID = playerID;
        this.vehicleID = vehicleID;
        this.name = name;
    }

    /**Stops the call.  Whatever is underway is left safe: stopped on the ground, or hovering.**/
    void cancel() {
        if (cancelled) {
            return;
        }
        cancelled = true;
        if (phase == Phase.TELEPORT_SPAWN) {
            //Mid-teleport: the vehicle only exists as saved data right now, so put it back first.
            finishTeleport(null);
            return;
        }
        stopVehicle();
        releaseChunk();
    }

    /**
     * Stops the call after something went wrong in it, leaving it as safe as {@link #cancel()} does, and tells the
     * player.  Nothing here may throw, as it's what's left when everything else has.
     */
    void fail() {
        try {
            cancel();
        } catch (RuntimeException e) {
            world.logError("Vehicle summon couldn't stop safely: " + e);
        }
        try {
            ISummonPlayer player = world.getPlayer(playerID);
            if (player != null) {
                message(player, LanguageSystem.INTERACT_PHONE_FAILED);
            }
        } catch (RuntimeException e) {
            //Nothing more to be done.
        }
    }

    /**
     * Runs one tick, spending at most about tickTime nanoseconds searching.  Driving and flying still
     * happen if it's 0.  Returns true when the job is finished and can be dropped.
     */
    boolean tick(long tickTime) {
        this.tickTime = tickTime;
        if (cancelled) {
            return true;
        }
        ISummonPlayer player = world.getPlayer(playerID);
        if (player == null) {
            //Player logged off or changed dimension.
            cancel();
            return true;
        }
        if (forcedChunk != null && world.getTime() % CHUNK_LOAD_INTERVAL == 0) {
            world.keepChunkLoaded(forcedChunk);
        }
        if (phase != Phase.LOCATE && phase != Phase.TELEPORT_SPAWN && (vehicle == null || !vehicle.isValid())) {
            message(player, LanguageSystem.INTERACT_PHONE_LOSTCONTACT);
            releaseChunk();
            return true;
        }
        ++phaseTicks;
        if (phase != Phase.LOCATE && phase != Phase.TELEPORT_SPAWN && !isFlying()) {
            UUID riderID = vehicle.getRiderID();
            if (riderID == null && trailer != null && vehicle.getTowedRiderID() != null) {
                //Someone's got into the trailer it's bringing.  Stop, parked, rather than tow them off or teleport them.
                park();
                message(player, LanguageSystem.INTERACT_PHONE_INUSE);
                releaseChunk();
                return true;
            }
            if (riderID != null) {
                //Someone's got in, maybe while the route was planned.  Hand it over to them, rather than move it out from under them.
                stopControls();
                if (!riderID.equals(playerID)) {
                    message(player, LanguageSystem.INTERACT_PHONE_INUSE);
                }
                releaseChunk();
                return true;
            }
        }
        if (isFlying()) {
            if (vehicle.hasPlayerRider()) {
                //A player has got in mid-flight.  Hand it over to them.
                vehicle.releaseHold();
                stopControls();
                return true;
            }
            if (!flightTimedOut && ++flightTicks > FLIGHT_TIMEOUT) {
                //Taking too long, likely blocked.
                return giveUpFlying(player);
            }
        }
        switch (phase) {
            case LOCATE: {
                boolean done = locate(player);
                if (done) {
                    refused = true;
                }
                return done;
            }
            case FIND_SPOT:
                return findSpot(player);
            case PLAN_GROUND:
                return planGround(player);
            case REPLAN:
                return replan(player);
            case TELEPORT_SPAWN:
                return finishTeleport(player);
            case HITCH:
                return hitch(player);
            case DRIVE:
                return drive(player);
            case CLIMB:
            case FLY_TO_PLAYER:
            case FLY_TO_LANDING:
            case DESCEND:
                return fly(player);
            case FIND_LANDING:
                return findLanding(player);
            case PLAN_FLIGHT:
                return planFlight(player);
        }
        return true;
    }

    /**Forgets what drives have learnt of every kind of vehicle, for tests.**/
    static void forgetDriving() {
        driveMemory.clear();
    }

    /**What step the call is at, for tests.**/
    Phase getPhase() {
        return phase;
    }

    /**True if the call was refused before planning or moving the vehicle.**/
    boolean wasRefused() {
        return refused;
    }

    /**True if this call is currently running a time-sliced search and needs a share of the tick's search budget.**/
    boolean isSearching() {
        return phase == Phase.FIND_SPOT || phase == Phase.PLAN_GROUND || phase == Phase.REPLAN || phase == Phase.PLAN_FLIGHT || phase == Phase.FIND_LANDING || (phase == Phase.DRIVE && followPlanner != null);
    }

    /**The height the aircraft's origin flies at, for tests.**/
    double getCruiseY() {
        return cruiseY;
    }

    /**The route being driven, or null if none, for tests.**/
    Route getRoute() {
        return route;
    }

    /**How many plans to follow the caller this call has started, for tests.**/
    int getFollows() {
        return follows;
    }

    /**How many times the route ahead has been checked for blocks put in the way, and found them, for tests.**/
    int getRechecks() {
        return rechecks;
    }

    int getRechecksBlocked() {
        return rechecksBlocked;
    }

    /**True while a plan to follow the caller is being worked out, for tests.**/
    boolean isPlanningToFollow() {
        return followPlanner != null;
    }

    /**True while the summon flight is flying the aircraft in, or holding it while we find it somewhere to go after timing out.**/
    private boolean isFlying() {
        return phase == Phase.CLIMB || phase == Phase.FLY_TO_PLAYER || phase == Phase.FIND_LANDING || phase == Phase.FLY_TO_LANDING || phase == Phase.DESCEND || (phase == Phase.FIND_SPOT && spotPurpose == SpotPurpose.FLIGHT_TIMEOUT);
    }

    private void setPhase(Phase phase) {
        this.phase = phase;
        this.phaseTicks = 0;
        this.flightProgressTicks = 0;
        //A plan to follow the caller is only for the route being driven.
        this.followPlanner = null;
    }

    //-----FINDING THE VEHICLE-----

    private boolean locate(ISummonPlayer player) {
        vehicle = world.getLoadedVehicle(vehicleID);
        if (vehicle == null) {
            if (forcedChunk == null) {
                Point3D lastPosition = world.getLastPosition(vehicleID);
                if (lastPosition == null) {
                    //Calls between dimensions aren't supported, but say so if that's where it is.
                    message(player, world.isInOtherWorld(vehicleID) ? LanguageSystem.INTERACT_PHONE_OTHERDIMENSION : LanguageSystem.INTERACT_PHONE_NOTFOUND);
                    return true;
                }
                if (isBeyondCallRange(player, lastPosition)) {
                    //Refuse before loading its chunk, as that's all it would be loaded for.
                    message(player, LanguageSystem.INTERACT_PHONE_TOOFAR);
                    return true;
                }
                forcedChunk = lastPosition;
                world.keepChunkLoaded(forcedChunk);
                message(player, LanguageSystem.INTERACT_PHONE_CALLING);
            } else if (phaseTicks > LOAD_TIMEOUT) {
                //It's not where it was last seen, so it's been picked up or destroyed, or placed again in another dimension.  Stop looking for it here.
                message(player, world.isInOtherWorld(vehicleID) ? LanguageSystem.INTERACT_PHONE_OTHERDIMENSION : LanguageSystem.INTERACT_PHONE_NOANSWER);
                world.forgetPosition(vehicleID);
                releaseChunk();
                return true;
            }
            return false;
        }

        //Found it.  If it's only just loaded, wait for it to tick so its collision boxes are in place.
        if (!vehicle.isSettled()) {
            if (phaseTicks > LOAD_TIMEOUT) {
                message(player, LanguageSystem.INTERACT_PHONE_NOANSWER);
                releaseChunk();
                return true;
            }
            return false;
        }

        //An earlier call that was cut off may have left it with the controls on.  Hold it still while this one works out what to do.
        if (vehicle.isMarkedDriving()) {
            park();
        }

        //The server may limit how far away a vehicle can be called from.
        if (isBeyondCallRange(player, vehicle.getPosition())) {
            message(player, LanguageSystem.INTERACT_PHONE_TOOFAR);
            releaseChunk();
            return true;
        }

        //Check the caller may still call it.  Its owner may have given it a key since it was registered on this phone.
        UUID keyID = vehicle.getKeyID();
        if (keyID != null && !player.hasKey(keyID)) {
            message(player, LanguageSystem.INTERACT_PHONE_NEEDKEYCALL);
            releaseChunk();
            return true;
        }

        //Check it can come.
        if (vehicle.getRiderID() != null) {
            message(player, LanguageSystem.INTERACT_PHONE_INUSE);
            releaseChunk();
            return true;
        }
        if (vehicle.isTowed()) {
            //It can't drive while it's hitched to something, and moving it would tear it off.
            message(player, LanguageSystem.INTERACT_PHONE_TOWED);
            releaseChunk();
            return true;
        }
        //It has to be able to get here under its own power: not broken, with a working engine, and fuel if that needs it.
        boolean isAircraft = vehicle.isAircraft();
        boolean flyIn = isAircraft && vehicle.canFlyIn();
        LanguageEntry notReady = null;
        if (vehicle.isWrecked()) {
            notReady = LanguageSystem.INTERACT_PHONE_WRECKED;
        } else if (!vehicle.hasWorkingEngine(isAircraft)) {
            notReady = LanguageSystem.INTERACT_PHONE_NOENGINE;
        } else if (vehicle.isOutOfFuel(isAircraft)) {
            notReady = LanguageSystem.INTERACT_PHONE_NOFUEL;
        }
        if (notReady != null) {
            message(player, notReady);
            releaseChunk();
            return true;
        }
        shape = vehicle.getShape();
        kind = vehicle.getKind();
        medium = isAircraft ? Medium.LAND : vehicle.getMedium();
        reportShape(player);
        planCenter = player.getPosition().copy();
        frontAngle = getLookAngle(player);
        //Already loaded and within range: it makes its own way over, no teleporting.
        driveOnly = forcedChunk == null && !isFar(player);
        if (!driveOnly && vehicle.getTowedCount() > 0) {
            //From afar it brings what it tows, if that's one trailer it can drive in with, or else leaves it.
            trailer = !isAircraft && medium == Medium.LAND ? vehicle.getTrailer() : null;
            if (trailer == null) {
                leaveTowedReason = LanguageSystem.INTERACT_PHONE_TRAILERSLEFT;
            } else if (vehicle.getTowedRiderID() != null) {
                message(player, LanguageSystem.INTERACT_PHONE_INUSE);
                releaseChunk();
                return true;
            } else {
                //It brakes and speeds up differently with a trailer on, so drives remember the two together.
                kind = kind + "+" + vehicle.getTowedKind();
            }
        }
        placeShape = trailer != null ? shape.withTrailer(trailer) : shape;
        if (flyIn) {
            landingChecker = new PoseChecker(new TerrainMap(world.getTerrain()), shape);
            if (isIndoors(player)) {
                message(player, LanguageSystem.INTERACT_PHONE_INDOORS);
                releaseChunk();
                return true;
            }
            return startFlight(player);
        }
        if (isAircraft) {
            return teleportAircraftToGround(player);
        }
        return startGroundPlanning(player);
    }

    /**True if the position is further across from the player than the server lets vehicles be called from.**/
    private boolean isBeyondCallRange(ISummonPlayer player, Point3D position) {
        double maxDistance = world.getMaxCallDistance();
        return maxDistance > 0 && horizontalDistance(player.getPosition(), position) > maxDistance;
    }

    /**Stops keeping the vehicle's old chunk loaded.  It unloads on its own shortly after.**/
    private void releaseChunk() {
        forcedChunk = null;
    }

    private double getSummonDistance() {
        double distance = vehicle.getSummonDistance();
        return distance > 0 ? distance : DEFAULT_SUMMON_DISTANCE;
    }

    /**How fast the vehicle drives in, in m/s.**/
    private double getCruiseSpeed() {
        double speed = vehicle.getSummonSpeed();
        return (speed > 0 ? speed : DEFAULT_SUMMON_SPEED) / 3.6;
    }

    /**
     * The yaw for the vehicle to pull up at with the side its summonArrivalAngle says facing the target.  Its left is
     * 90 degrees anticlockwise of its nose, so with the left side to the target the nose points 90 degrees round from
     * it, and each degree the angle goes round towards the front turns the nose a degree towards the target.
     */
    private double getArrivalYaw(Point3D from, Point3D target) {
        return yawTowards(from, target) - 90 + vehicle.getArrivalAngle();
    }

    private boolean isFar(ISummonPlayer player) {
        Point3D playerPosition = player.getPosition();
        Point3D position = vehicle.getPosition();
        return Math.hypot(position.x - playerPosition.x, position.z - playerPosition.z) > getSummonDistance() + 8 || Math.abs(position.y - playerPosition.y) > 30;
    }

    //-----GROUND PLANNING-----

    /**Starts planning the drive in.  Returns true if the job's over, as it's nearby but not on ground it can drive from.**/
    private boolean startGroundPlanning(ISummonPlayer player) {
        kinematics = vehicle.getKinematics();
        if (!startPlanner(driveOnly)) {
            park();
            message(player, LanguageSystem.INTERACT_PHONE_NOWAYFROMHERE);
            return true;
        }
        //Answer straight away and start up while the route's planned, so the wait for it feels like setting off.
        message(player, LanguageSystem.INTERACT_PHONE_ONITSWAY);
        vehicle.startEngines();
        return false;
    }

    /**
     * Starts planning the drive in to planCenter, from where the vehicle is if fromHere is set, or else from anywhere it
     * can be placed.  Returns false, and starts nothing, if it's to set off from here but isn't on ground it can drive from.
     */
    private boolean startPlanner(boolean fromHere) {
        TerrainMap terrain = newTerrain();
        planner = newPlanner(terrain, planCenter, frontAngle, true);
        if (fromHere) {
            Point3D position = vehicle.getPosition();
            int x = (int) Math.floor(position.x);
            int z = (int) Math.floor(position.z);
            int y = terrain.findSurface(x, z, (int) Math.floor(position.y + shape.bottom + 0.5), 1, 2, shape.top - shape.bottom);
            if (y == TerrainMap.NO_SURFACE) {
                planner = null;
                return false;
            }
            planner.setStart(position.x, y, position.z, vehicle.getYaw());
        }
        setPhase(Phase.PLAN_GROUND);
        return true;
    }

    /**A fresh look at the world, as a vehicle of this one's medium drives on it.**/
    private TerrainMap newTerrain() {
        return new TerrainMap(world.getTerrain(), medium);
    }

    /**
     * A planner for the drive in to the center, with the player there looking along the angle, on the terrain.  If
     * mayStop isn't set it only plans driving forward, as for a vehicle that's on its way and shouldn't stop to back up
     * or turn on the spot.
     */
    private RoutePlanner newPlanner(TerrainMap terrain, Point3D center, double lookAngle, boolean mayStop) {
        RoutePlanner.Settings settings = new RoutePlanner.Settings();
        settings.summonDistance = getSummonDistance();
        settings.cruiseSpeed = getCruiseSpeed();
        settings.turnRadius = getTurnRadius();
        settings.allowReverse = mayStop && REVERSE_ENABLED && vehicle.canReverse();
        settings.allowPivot = mayStop && PIVOT_ENABLED && vehicle.canPivot();
        settings.pivotRate = PIVOT_RATE;
        settings.trailer = trailer;
        setArrival(settings.arrival);
        return new RoutePlanner(new PoseChecker(terrain, shape), kinematics, settings, center, Math.toDegrees(lookAngle));
    }

    /**Sets the arrival settings to pull up the way the vehicle says: which side to the player, how far off, lined up how.**/
    private void setArrival(ArrivalPlanner.Settings settings) {
        settings.arrivalAngle = vehicle.getArrivalAngle();
        if (vehicle.getArrivalGap() > 0) {
            settings.gap = vehicle.getArrivalGap();
        }
        double[] align = vehicle.getAlignPoint(settings.arrivalAngle);
        settings.alignX = align[0];
        settings.alignZ = align[1];
    }

    /**
     * Starts looking for somewhere by the player at the center to put the vehicle, rather than drive it, for the
     * purpose.  It's pulled up the way it would be driving in, but may go further out to find somewhere it fits.
     */
    private void startSpotSearch(Point3D center, SpotPurpose purpose) {
        ArrivalPlanner.Settings settings = new ArrivalPlanner.Settings();
        setArrival(settings);
        settings.drivesIn = false;
        settings.maxExtraGap = PLACEMENT_MAX_EXTRA_GAP;
        placementSearch = new ArrivalSearch(new PoseChecker(newTerrain(), placeShape), settings, center, Math.toDegrees(frontAngle));
        spotPurpose = purpose;
        spotCenter = center.copy();
        setPhase(Phase.FIND_SPOT);
    }

    /**Carries on the spot search, and acts on its result when it's done.**/
    private boolean findSpot(ISummonPlayer player) {
        if (!placementSearch.step(tickTime)) {
            return false;
        }
        if (placementSearch.hasNoWater()) {
            //A boat, and the player's gone somewhere with no water near since it was planned.
            placementSearch = null;
            park();
            message(player, LanguageSystem.INTERACT_PHONE_NOWATER);
            releaseChunk();
            return true;
        }
        RouteGoal spot = placementSearch.getGoals().isEmpty() ? null : placementSearch.getGoals().get(0);
        placementSearch = null;
        if (spot == null && trailer != null && (spotPurpose == SpotPurpose.FALLBACK || spotPurpose == SpotPurpose.STUCK)) {
            //No room for it and its trailer.  Look again for it alone, and leave the trailer where it is.
            leaveTrailer(LanguageSystem.INTERACT_PHONE_TRAILERLEFT);
            startSpotSearch(spotCenter, spotPurpose);
            return false;
        }
        switch (spotPurpose) {
            case FALLBACK: {
                if (spot != null) {
                    teleportToGround(spot.getGround(), spot.yaw, null, LanguageSystem.INTERACT_PHONE_PARKEDCLOSEST);
                    return false;
                }
                break;
            }
            case AIRCRAFT: {
                if (spot != null) {
                    teleportToGround(spot.getGround(), spot.yaw, null, LanguageSystem.INTERACT_PHONE_BROUGHT);
                    return false;
                }
                break;
            }
            case STUCK: {
                if (spot != null) {
                    teleportToGround(spot.getGround(), spot.yaw, null, LanguageSystem.INTERACT_PHONE_STUCKTELEPORT);
                    return false;
                }
                park();
                message(player, LanguageSystem.INTERACT_PHONE_STUCK);
                releaseChunk();
                return true;
            }
            case FLIGHT_TIMEOUT: {
                if (driveOnly) {
                    //Never searched for a nearby one, but in case: it's never teleported.
                    return stopFlightWhereItIs(player);
                }
                //Stop the flight before saving the aircraft to move it, or it'd fly back to its old target once placed.
                vehicle.stopFlight();
                if (spot != null) {
                    //It'll be on the ground, so gear down.
                    vehicle.setGearUp(false);
                    teleportToGround(spot.getGround(), spot.yaw, null, LanguageSystem.INTERACT_PHONE_BROUGHT);
                    return false;
                }
                //Nowhere on the ground either.  Stay up where it is until a player gets in.
                vehicle.holdInAir();
                stopControls();
                message(player, LanguageSystem.INTERACT_PHONE_HOVERINGSTUCK);
                return true;
            }
        }
        //Nothing fits in front of the player.
        park();
        message(player, LanguageSystem.INTERACT_PHONE_NOROOM);
        releaseChunk();
        return true;
    }

    /**Stops bringing the trailer: if the vehicle's teleported, it's left where it is, and the player's told why.**/
    private void leaveTrailer(LanguageEntry reason) {
        trailer = null;
        placeShape = shape;
        leaveTowedReason = reason;
        kind = vehicle.getKind();
    }

    /**
     * Returns the radius of the tightest circle the vehicle can drive round at {@link #TURN_SPEED},
     * plus {@link #TURN_RADIUS_MARGIN}, or infinity if it can't steer.
     */
    private double getTurnRadius() {
        return TURN_RADIUS_MARGIN * kinematics.getTurnRadius(TURN_SPEED);
    }

    /**
     * How far round from in front of the player an offset from them is: 0 ahead, 1 ahead to one side,
     * 2 to the side, 3 behind to one side, and 4 behind.
     */
    private int getSector(double dx, double dz) {
        return (int) Math.round(getAngleOffFront(dx, dz) / 45);
    }

    /**How far round from straight ahead of the player an offset from them is, in degrees from 0 to 180.**/
    private double getAngleOffFront(double dx, double dz) {
        return Math.abs(RotationMatrix.clampAngle(Math.toDegrees(Math.atan2(dx, dz) - frontAngle)));
    }

    /**The horizontal direction the player is looking, as an angle for sin/cos (x, z).**/
    private static double getLookAngle(ISummonPlayer player) {
        Point3D look = player.getLookDirection();
        return Math.atan2(look.x, look.z);
    }

    private boolean planGround(ISummonPlayer player) {
        if (!planner.step(tickTime)) {
            return false;
        }
        reportPlanTimings(player);
        if (planner.hasNoWater()) {
            //A boat with no water near the player to come to.  It stays where it is.
            planner = null;
            park();
            message(player, LanguageSystem.INTERACT_PHONE_NOWATER);
            releaseChunk();
            return true;
        }
        reportGoal(player);
        if (!planner.getGoals().isEmpty()) {
            fallbackGoal = planner.getGoals().get(0);
        }
        Route found = planner.getRoute();
        if (found == null) {
            return groundFallback(player);
        }
        //It already said it's on its way when planning started.
        startRoute(player, found, null);
        return false;
    }

    /**
     * Tells the player what shape planning thinks the vehicle has, if summon debugging is on, and logs every box of it.
     * Everything that keeps the vehicle off blocks and the player goes by this shape.
     */
    private void reportShape(ISummonPlayer player) {
        if (world.isDebugEnabled()) {
            for (String line : vehicle.describeShape(shape)) {
                player.debugMessage(line);
            }
            for (String line : vehicle.describeShapeBoxes(shape)) {
                world.logError(line);
            }
        }
    }

    /**Tells the player where the vehicle's to pull up, and how near the player that is, if summon debugging is on.**/
    private void reportGoal(ISummonPlayer player) {
        if (world.isDebugEnabled()) {
            List<RouteGoal> goals = planner.getGoals();
            if (goals.isEmpty()) {
                player.debugMessage(String.format("Summon goal: none fits by the player, even pulling up %.2f away", planner.getArrival().getGap()));
                return;
            }
            RouteGoal goal = planner.getRoute() != null ? planner.getRoute().goal : goals.get(0);
            for (String line : SummonPlanReport.getGoal(goal, planner.getArrival(), shape, planner.getArrivalCenter(), planner.getArrivalYaw(), goals.size())) {
                player.debugMessage(line);
            }
        }
    }

    /**Tells the player how long planning took, stage by stage, if summon debugging is on.**/
    private void reportPlanTimings(ISummonPlayer player) {
        if (world.isDebugEnabled()) {
            player.debugMessage("Summon plan: " + planner.getTimings());
        }
    }

    /**No route to the player.**/
    private boolean groundFallback(ISummonPlayer player) {
        boolean noRoom = planner.getGoals().isEmpty();
        planner = null;
        if (driveOnly) {
            //Close by, so no teleporting.
            park();
            message(player, noRoom ? LanguageSystem.INTERACT_PHONE_NOROOM : LanguageSystem.INTERACT_PHONE_NOWAYFROMHERE);
            return true;
        }
        if (fallbackGoal != null) {
            //There's room by the player, we just can't drive there.  Bring it straight to them.
            teleportToGround(fallbackGoal.getGround(), fallbackGoal.yaw, null, LanguageSystem.INTERACT_PHONE_NOWAYTELEPORT);
            return false;
        }
        //No room right by the player.  Look further out for anywhere it fits.
        startSpotSearch(player.getPosition(), SpotPurpose.FALLBACK);
        return false;
    }

    /**
     * Sets off along the route, placing the vehicle at its start first if that's where it starts from.  The message
     * is sent as it sets off, unless it's null.
     */
    private void startRoute(ISummonPlayer player, Route newRoute, LanguageEntry startMessage) {
        route = newRoute;
        planRouteSpeeds();
        planMarkers = getPlanMarkers(planner);
        planner = null;
        if (route.placed) {
            Route.Pose start = route.getStart();
            teleport(new Point3D(start.x, start.y + shape.groundOffset(), start.z), start.yaw, spawnSpeed, Phase.DRIVE, startMessage);
        } else {
            if (startMessage != null) {
                message(player, startMessage);
            }
            beginDriving();
        }
    }

    /**
     * Plans the speed to be doing along the route: see {@link SpeedProfile}.  A vehicle that's placed to drive in sets
     * off at the speed planned for there, if it's placed moving, and one already on its way at the speed it's doing.
     */
    private void planRouteSpeeds() {
        SpeedProfile.Settings settings = new SpeedProfile.Settings();
        settings.cruiseSpeed = getCruiseSpeed();
        settings.steeringMargin = TURN_RADIUS_MARGIN;
        plannedBraking = getPlannedBraking();
        settings.braking = plannedBraking;
        settings.minSpeed = MIN_SPEED;
        double startSpeed;
        if (route.placed) {
            //Placed with a trailer, it stands until the two are hitched again.
            startSpeed = SPAWN_MOVING && trailer == null ? Double.MAX_VALUE : 0;
        } else {
            startSpeed = getSpeed();
        }
        profile = SpeedProfile.plan(route, kinematics, settings, startSpeed);
        spawnSpeed = route.placed && SPAWN_MOVING && trailer == null ? profile.speeds[0] : 0;
    }

    /**
     * How hard to plan to brake, in m/s per second: {@link #BRAKING}, or less if this drive or an earlier one of this
     * kind of vehicle has found its brakes can't be counted on for that.
     */
    private double getPlannedBraking() {
        if (driver != null && driver.hasLearntBraking()) {
            return DriveControls.getPlannedBraking(BRAKING, driver.getBraking(), driver.getCoasting());
        }
        if (Double.isNaN(driveMemory.getBraking(kind))) {
            return getUnlearntBraking(medium);
        }
        return driveMemory.getPlannedBraking(kind, BRAKING);
    }

    /**How hard to plan to brake before anything's been learnt of how a vehicle of the medium stops, in m/s per second.**/
    static double getUnlearntBraking(Medium medium) {
        return medium.onLand ? BRAKING : BRAKING_ON_WATER;
    }

    /**Remembers what the drive has learnt of how this kind of vehicle brakes and coasts, for the next drive of it.**/
    private void rememberDriving() {
        if (driver != null) {
            driveMemory.remember(kind, driver);
        }
    }

    /**How fast the vehicle's going, in m/s.**/
    private double getSpeed() {
        return vehicle.getSpeed();
    }

    /**
     * Markers showing the plan, if summon debugging is on: the route, where it sets off and pulls up, the other places
     * it could have pulled up, and the places the planner that found it aimed to set off from.  Null if debugging is off.
     */
    private List<VehicleDebugMarkers.Marker> getPlanMarkers(RoutePlanner planner) {
        if (!world.isDebugEnabled()) {
            return null;
        }
        List<VehicleDebugMarkers.Marker> markers = VehicleDebugMarkers.markers(route.getPoints(), VehicleDebugMarkers.Kind.PATH);
        markers.add(new VehicleDebugMarkers.Marker(route.getStart().getGround(), VehicleDebugMarkers.Kind.START));
        markers.add(new VehicleDebugMarkers.Marker(route.getEnd().getGround(), VehicleDebugMarkers.Kind.GOAL));
        markers.addAll(SummonPlanReport.getShapeMarkers(shape, route.goal));
        for (RouteGoal goal : planner.getGoals()) {
            if (goal != route.goal) {
                markers.add(new VehicleDebugMarkers.Marker(goal.getGround(), VehicleDebugMarkers.Kind.CANDIDATE));
            }
        }
        if (planner.getSpawnTargets() != null) {
            for (SpawnSelector.Target target : planner.getSpawnTargets()) {
                markers.add(new VehicleDebugMarkers.Marker(new Point3D(target.x, target.y, target.z), VehicleDebugMarkers.Kind.TARGET));
            }
        }
        return markers;
    }

    //-----TELEPORTING-----

    private void teleportToGround(Point3D groundSpot, double yaw, Phase next, LanguageEntry doneMessage) {
        teleport(new Point3D(groundSpot.x, groundSpot.y + shape.groundOffset(), groundSpot.z), yaw, 0, next, doneMessage);
    }

    private void teleport(Point3D position, double yaw, Phase next, LanguageEntry doneMessage) {
        teleport(position, yaw, 0, next, doneMessage);
    }

    /**
     * Moves the vehicle by saving it, removing it, and spawning it again from that save at the
     * new spot next tick: see {@link ISummonVehicle#remove}.  It's placed moving forwards at the speed, in m/s.
     */
    private void teleport(Point3D position, double yaw, double speed, Phase next, LanguageEntry doneMessage) {
        int towed = vehicle.getTowedCount();
        hitching = trailer != null && towed == 1;
        if (hitching) {
            //The trailer goes lined up behind it, on the same ground, which where it's put has room for.
            double[] behind = trailer.getLinedUp(position.x, position.z, yaw);
            double ground = position.y - shape.groundOffset();
            teleportData = vehicle.removeWithTrailer(position, yaw, new Point3D(behind[0], ground + trailer.shape.groundOffset(), behind[1]), behind[2]);
            leftTowedMessage = null;
        } else {
            teleportData = vehicle.remove(position, yaw, speed);
            leftTowedMessage = towed > 0 ? (leaveTowedReason != null ? leaveTowedReason : LanguageSystem.INTERACT_PHONE_TRAILERSLEFT) : null;
        }
        afterTeleport = next;
        afterTeleportMessage = doneMessage;
        vehicle = null;
        setPhase(Phase.TELEPORT_SPAWN);
    }

    private boolean finishTeleport(ISummonPlayer player) {
        vehicle = teleportData.spawn();
        releaseChunk();
        teleportData = null;
        if (afterTeleport == Phase.FLY_TO_PLAYER) {
            //Placed in the air.  Hold it there from the start, so nothing from here on can leave it to fall.
            flyTo(vehicle.getPosition().copy(), FLY_SPEED);
        }
        if (cancelled) {
            stopVehicle();
            //Cut off, it's still been moved, so if that was without what it was towing, the player's told, if they're here.
            if (leftTowedMessage != null) {
                ISummonPlayer caller = world.getPlayer(playerID);
                if (caller != null) {
                    message(caller, leftTowedMessage);
                }
            }
            return true;
        }
        if (player != null && leftTowedMessage != null) {
            message(player, leftTowedMessage);
        }
        leftTowedMessage = null;
        if (player != null && afterTeleportMessage != null) {
            message(player, afterTeleportMessage);
        }
        if (hitching) {
            //Hold it where it's put while it and the trailer put behind it hitch together again.
            park();
            setPhase(Phase.HITCH);
            return false;
        }
        return carryOnAfterTeleport();
    }

    /**Goes on to whatever was to come after the teleport: driving in, flying, or parking there if nothing.**/
    private boolean carryOnAfterTeleport() {
        if (afterTeleport == null) {
            park();
            return true;
        }
        setPhase(afterTeleport);
        if (afterTeleport == Phase.DRIVE) {
            beginDriving();
        }
        return false;
    }

    /**
     * Waits, parked, for the vehicle and the trailer teleported with it to hitch together again, which MTS does by
     * itself, then carries on.  If they haven't in {@link #HITCH_TIMEOUT}, it carries on alone, and the trailer stays
     * where it was put, parked.
     */
    private boolean hitch(ISummonPlayer player) {
        if (vehicle.getTowedCount() == 0) {
            if (phaseTicks <= HITCH_TIMEOUT) {
                return false;
            }
            leaveTrailer(null);
            message(player, LanguageSystem.INTERACT_PHONE_TRAILERUNHITCHED);
        }
        hitching = false;
        return carryOnAfterTeleport();
    }

    //-----DRIVING-----

    private void beginDriving() {
        setPhase(Phase.DRIVE);
        vehicle.startEngines();
        vehicle.setParkingBrake(false);
        lastProgressPosition = vehicle.getPosition().copy();
        directionChangeTick = 0;
        driveTimeout = getDriveTimeout();
        lastAlong = 0;
        lastWaiting = false;
        //Turn the wheel for the curve it sets off on, which a vehicle can do standing, and one placed is placed doing.
        double startRudder = DriveControls.getStartRudder(route, kinematics, getSpeed());
        vehicle.setRudder(startRudder);
        startTracking(startRudder);
        //Remember what the last route's drive learnt, for planning the next, then start learning afresh.
        rememberDriving();
        driver = new DriveControls(plannedBraking);
        //Mark it as driven, so it's parked if this call goes without letting go, and have MTS change gear up and down
        //as it goes, as it does for automatic gearboxes, or it'd stay in first.
        vehicle.beginDriving();
        driveReport = world.isDebugEnabled() ? new SummonDriveReport(route, profile, getCruiseSpeed(), profile.speeds[0]) : null;
    }

    /**Starts steering along the current route, from the rudder input the vehicle has, and looking out along it afresh.**/
    private void startTracking(double rudder) {
        PathTracker.Settings settings = new PathTracker.Settings();
        settings.braking = plannedBraking;
        tracker = new PathTracker(route, profile, kinematics, settings);
        tracker.setRudder(rudder);
        lastRudder = rudder;
        giveWay = new GiveWay(new GiveWay.Settings());
        GiveWay.Settings others = new GiveWay.Settings();
        others.maxWaitTicks = MAX_OBSTACLE_WAIT;
        giveWayToOthers = new GiveWay(others);
        obstacles.clear();
        terrainBlockedAt = -1;
    }

    /**
     * How long the vehicle may take to drive the current route, in ticks: {@link #MIN_DRIVE_TIMEOUT}, or longer for
     * routes that need more time than that at {@link #TURN_SPEED}, plus {@link #DRIVE_TIMEOUT_MARGIN}.
     * So it's 30 seconds for any route up to 60 blocks, and a long winding route still gets time to finish.  Each
     * change of direction gets {@link #DIRECTION_CHANGE_SECONDS} more, and turning on the spot the time it takes.
     */
    private int getDriveTimeout() {
        int timeout = Math.max(MIN_DRIVE_TIMEOUT, (int) Math.ceil((route.getLength() / TURN_SPEED + DRIVE_TIMEOUT_MARGIN) * 20));
        timeout += (int) Math.ceil(route.getPivotDegrees() / PIVOT_RATE * 20);
        return timeout + (int) Math.ceil(route.getCusps().size() * DIRECTION_CHANGE_SECONDS * 20);
    }

    private boolean drive(ISummonPlayer player) {
        if (planMarkers != null && (phaseTicks == DEBUG_SEND_DELAY || phaseTicks % DEBUG_RESEND_INTERVAL == 0)) {
            vehicle.sendDebugMarkers(planMarkers);
        }

        Point3D position = vehicle.getPosition();
        double speed = getSpeed();
        if (followPlanner != null) {
            stepFollow();
        }
        PathTracker.Command command = tracker.update(position.x, position.z, vehicle.getYaw(), speed);
        lastAlong = command.along;
        if (driveReport != null) {
            driveReport.record(command, speed);
        }
        //Get into gear for the way it's going, then steer and keep to the planned speed: see DriveControls.
        boolean shifting = !command.pivot && vehicle.shiftFor(command.reverse, speed);
        GiveWay.State way = giveWayToPlayer(player, command, speed);
        GiveWay.State otherWay = giveWayToOthers(player, command, speed);
        lastWaiting = way == GiveWay.State.WAITING || otherWay == GiveWay.State.WAITING;
        if (way == GiveWay.State.GAVE_UP) {
            reportDrive(player, "player in the way", command, speed);
            park();
            message(player, LanguageSystem.INTERACT_PHONE_BLOCKED);
            return true;
        }
        if (otherWay == GiveWay.State.GAVE_UP) {
            //Something that isn't moving out of its way: deal with it as with anything else it's stuck behind.
            return onStuck(player);
        }
        recheckRoute(player, command, speed);
        boolean blockedAhead = !command.pivot && terrainBlockedAt >= 0 && terrainBlockedAt - command.along <= driver.getStoppingDistance(speed) + BLOCKED_LOOKAHEAD_MARGIN;
        if (blockedAhead && followPlanner == null && speed < DriveControls.HOLD_SPEED) {
            //Stopped short of a block put in its way, with no way round it planned: deal with it as with being stuck.
            return onStuck(player);
        }
        if (lastWaiting || blockedAhead) {
            //Stop short of what's in the way, or where it next changes direction if that's sooner, and hold there.
            double stopDistance = Math.max(0, command.legRemaining);
            if (way == GiveWay.State.WAITING) {
                stopDistance = Math.min(stopDistance, giveWay.getStopDistance(command.along));
            }
            if (otherWay == GiveWay.State.WAITING) {
                stopDistance = Math.min(stopDistance, giveWayToOthers.getStopDistance(command.along));
            }
            if (blockedAhead) {
                stopDistance = Math.min(stopDistance, Math.max(0, terrainBlockedAt - command.along));
            }
            applyControls(driver.stopWithin(command, speed, vehicle.isGoingInReverse(), stopDistance));
            //Waiting for them isn't being stuck, and the time it takes isn't the drive's.
            directionChangeTick = phaseTicks;
            lastProgressPosition.set(position);
            ++driveTimeout;
            return checkProgress(player, position);
        }
        DriveControls.Controls controls = driver.update(command, speed, vehicle.isGoingInReverse(), shifting);
        if (controls.park) {
            reportDrive(player, controls.parkReason, command, speed);
            park();
            message(player, LanguageSystem.INTERACT_PHONE_ARRIVED);
            return true;
        }
        if (command.changedDirection) {
            directionChangeTick = phaseTicks;
            lastProgressPosition.set(position);
        }
        if (command.pivot) {
            return pivot(player, position, controls);
        }
        applyControls(controls);
        startFollowIfMoved(player, command, speed);
        return checkProgress(player, position);
    }

    /**Does what the controls say to the vehicle.**/
    private void applyControls(DriveControls.Controls controls) {
        if (controls.straightened) {
            tracker.setRudder(0);
        }
        lastRudder = controls.rudder;
        vehicle.setRudder(controls.rudder);
        vehicle.setThrottle(controls.throttle);
        vehicle.setBrake(controls.brake);
    }

    /**
     * Turns the vehicle on the spot as the command says.  MTS only skid steers a vehicle that's all but stopped, with
     * an engine running in neutral and the brakes off, so it stops first, held straight, then shifts to neutral and
     * lets go of the brakes, and the steering turns it.  Once it's lined up, the next way it goes shifts back into
     * gear, from neutral without stopping.  Turning doesn't move it, so it's not counted as stuck meanwhile.
     */
    private boolean pivot(ISummonPlayer player, Point3D position, DriveControls.Controls controls) {
        directionChangeTick = phaseTicks;
        if (controls.neutral) {
            vehicle.setParkingBrake(false);
            vehicle.shiftToNeutral();
        }
        applyControls(controls);
        return checkProgress(player, position);
    }

    /**
     * Checks the vehicle's getting somewhere, and returns true if the job's over as it's stuck or taken too long.
     * Stopping to change direction doesn't count as stuck.
     */
    private boolean checkProgress(ISummonPlayer player, Point3D position) {
        if (phaseTicks % STUCK_CHECK_INTERVAL == 0) {
            boolean stuck = phaseTicks - directionChangeTick >= STUCK_CHECK_INTERVAL && lastProgressPosition.isDistanceToCloserThan(position, 1.5);
            lastProgressPosition.set(position);
            if (stuck || phaseTicks > driveTimeout) {
                return onStuck(player);
            }
        }
        return false;
    }

    /**
     * Starts planning the way to where the caller is now if they've walked off from where the vehicle's headed, every
     * so often, while it's driving forward, not waiting and with a fair way still to go.  It plans from a little further
     * along the route, so it keeps driving meanwhile: see {@link #stepFollow}.  Only so many plans, so far apart.
     */
    private void startFollowIfMoved(ISummonPlayer player, PathTracker.Command command, double speed) {
        if (followPlanner != null || phaseTicks % FOLLOW_CHECK_INTERVAL != FOLLOW_CHECK_TICK || follows >= MAX_FOLLOWS || command.reverse || (follows > 0 && world.getTime() - lastFollowTime < FOLLOW_MIN_INTERVAL)) {
            return;
        }
        double gap = vehicle.getArrivalGap() > 0 ? vehicle.getArrivalGap() : DEFAULT_ARRIVAL_GAP;
        if (horizontalDistance(player.getPosition(), planCenter) < Math.max(FOLLOW_MIN_MOVE, gap)) {
            return;
        }
        if (startPlanAhead(player, command, speed, command.legRemaining)) {
            ++follows;
            lastFollowTime = world.getTime();
        }
    }

    /**
     * Starts planning the way to where the caller is now from a little further along the route, no further on than the
     * distance, so the vehicle drives on meanwhile: see {@link #stepFollow}.  Returns false, and starts nothing, if
     * there's no room for that.
     */
    private boolean startPlanAhead(ISummonPlayer player, PathTracker.Command command, double speed, double distance) {
        int start = getFollowStart(profile.distances, command.along, distance, speed);
        if (start < 0) {
            return false;
        }
        Route.Pose pose = route.poses.get(start);
        followStart = start;
        followCenter = player.getPosition().copy();
        followFrontAngle = getLookAngle(player);
        followPlanner = newPlanner(newTerrain(), followCenter, followFrontAngle, false);
        followPlanner.setStart(pose.x, pose.y, pose.z, pose.yaw);
        return true;
    }

    /**
     * Every so often, checks the route ahead still fits on the world as it is now, as blocks may have been put on it
     * since it was planned.  If one has, it plans a way round from before there, as when following the caller, and
     * stops short of it meanwhile, or if there's no room to, stops and deals with it as with being stuck.  A fresh look
     * at the world, at most {@link #MAX_RECHECK_POSES} poses of the route.
     */
    private void recheckRoute(ISummonPlayer player, PathTracker.Command command, double speed) {
        if (phaseTicks % RECHECK_INTERVAL != RECHECK_TICK || command.pivot) {
            return;
        }
        ++rechecks;
        PoseChecker checker = new PoseChecker(newTerrain(), shape);
        int i = Arrays.binarySearch(profile.distances, command.along);
        i = i >= 0 ? i : -i - 1;
        double fitsTo = command.along;
        double distance = speed * (FOLLOW_LEAD_TIME + RECHECK_INTERVAL * DriveControls.TICK) + driver.getStoppingDistance(speed) + BLOCKED_LOOKAHEAD_MARGIN;
        terrainBlockedAt = -1;
        for (int checked = 0; checked < MAX_RECHECK_POSES && i < route.poses.size() && profile.distances[i] <= command.along + distance; i += RECHECK_STRIDE, ++checked) {
            Route.Pose pose = route.poses.get(i);
            if (!checker.canDrive(pose.x, pose.y, pose.z, pose.yaw)) {
                terrainBlockedAt = fitsTo;
                break;
            }
            fitsTo = profile.distances[i];
        }
        if (terrainBlockedAt < 0) {
            return;
        }
        ++rechecksBlocked;
        if (followPlanner == null || profile.distances[followStart] > terrainBlockedAt) {
            //Nothing planned yet sets off before it.
            followPlanner = null;
            startPlanAhead(player, command, speed, Math.min(command.legRemaining, terrainBlockedAt - command.along));
        }
    }

    /**
     * Where a vehicle the distance along a route, going at the speed in m/s, sets off along a plan to follow the caller
     * from: the index of the first pose {@link #FOLLOW_LEAD_TIME} ahead of it, or -1 if that's past where it next stops,
     * or leaves too little of the route to be worth it.  The distances are how far along the route each pose is, as
     * {@link SpeedProfile#distances}, and legRemaining how far it is to where it next stops.
     */
    static int getFollowStart(double[] distances, double along, double legRemaining, double speed) {
        double lead = Math.max(FOLLOW_MIN_LEAD, speed * FOLLOW_LEAD_TIME);
        if (lead >= legRemaining || distances[distances.length - 1] - (along + lead) < FOLLOW_MIN_LEFT) {
            return -1;
        }
        int index = Arrays.binarySearch(distances, along + lead);
        index = index >= 0 ? index : -index - 1;
        return index < distances.length - 1 ? index : -1;
    }

    /**
     * Carries on planning the way to where the caller's walked to, and once it's done, joins it on to the route where it
     * sets off, and drives on along that without stopping.  If there's no way, or the vehicle's got there or is waiting
     * for something in its way meanwhile, it drives on as it was.
     */
    private void stepFollow() {
        if (!followPlanner.step(tickTime)) {
            return;
        }
        RoutePlanner found = followPlanner;
        followPlanner = null;
        Route next = found.getRoute();
        if (next == null || next.poses.size() < 2 || lastWaiting || profile.distances[followStart] < lastAlong + FOLLOW_MIN_JOIN) {
            return;
        }
        //Join it on from the pose it's at or just past.
        int from = Arrays.binarySearch(profile.distances, lastAlong);
        from = from >= 0 ? from : Math.max(0, -from - 2);
        route = route.joinedTo(from, followStart, next);
        planCenter = followCenter;
        frontAngle = followFrontAngle;
        planRouteSpeeds();
        planMarkers = getPlanMarkers(found);
        startTracking(lastRudder);
        lastAlong = 0;
        //It has the new route's time to drive it in from here.
        driveTimeout = phaseTicks + getDriveTimeout();
        if (driveReport != null) {
            driveReport = new SummonDriveReport(route, profile, getCruiseSpeed(), profile.speeds[0]);
        }
    }

    /**
     * Looks along the route ahead, as far as it takes to stop and a bit, for the player, and says whether to carry on,
     * wait for them, or give up waiting.  Routes keep off the player, but they may have walked into its way since it
     * was planned.  Turning on the spot it doesn't look, as it doesn't go anywhere.
     */
    private GiveWay.State giveWayToPlayer(ISummonPlayer player, PathTracker.Command command, double speed) {
        double blockedAt = -1;
        double lookahead = 0;
        if (!command.pivot) {
            lookahead = giveWay.getLookahead(driver.getStoppingDistance(speed));
            Point3D playerPosition = player.getPosition();
            blockedAt = GiveWay.findBlocked(route, profile.distances, shape, command.along, lookahead, playerPosition.x, playerPosition.y, playerPosition.z, PLAYER_RADIUS, PLAYER_HEIGHT);
            if (trailer != null) {
                double trailerAt = GiveWay.findBlocked(route, profile.distances, trailer, command.along, lookahead, playerPosition.x, playerPosition.y, playerPosition.z, PLAYER_RADIUS, PLAYER_HEIGHT);
                if (trailerAt >= 0 && (blockedAt < 0 || trailerAt < blockedAt)) {
                    blockedAt = trailerAt;
                }
            }
        }
        return giveWay.update(blockedAt, command.along, lookahead);
    }

    /**
     * Looks along the route ahead, as {@link #giveWayToPlayer} does, for anything else in the way: other players,
     * animals and vehicles.  It asks the world what's there only every {@link #OBSTACLE_CHECK_INTERVAL} ticks, in a box
     * round the route ahead as far as it'd look by the next time, and checks what it found every tick.
     */
    private GiveWay.State giveWayToOthers(ISummonPlayer player, PathTracker.Command command, double speed) {
        double blockedAt = -1;
        double lookahead = 0;
        if (!command.pivot) {
            lookahead = giveWayToOthers.getLookahead(driver.getStoppingDistance(speed));
            if (phaseTicks % OBSTACLE_CHECK_INTERVAL == OBSTACLE_CHECK_TICK) {
                findObstacles(player, command.along, lookahead + speed * OBSTACLE_CHECK_INTERVAL * DriveControls.TICK);
            }
            for (double[] box : obstacles) {
                double at = GiveWay.findBlocked(route, profile.distances, shape, command.along, lookahead, box[0], box[1], box[2], box[3], box[4], box[5], OBSTACLE_MARGIN);
                if (at >= 0 && (blockedAt < 0 || at < blockedAt)) {
                    blockedAt = at;
                }
                if (trailer != null) {
                    double trailerAt = GiveWay.findBlocked(route, profile.distances, trailer, command.along, lookahead, box[0], box[1], box[2], box[3], box[4], box[5], OBSTACLE_MARGIN);
                    if (trailerAt >= 0 && (blockedAt < 0 || trailerAt < blockedAt)) {
                        blockedAt = trailerAt;
                    }
                }
            }
        }
        return giveWayToOthers.update(blockedAt, command.along, lookahead);
    }

    /**Asks the world what's in a box round the vehicle's route from along to the distance further on, besides the caller.**/
    private void findObstacles(ISummonPlayer player, double along, double distance) {
        int i = Arrays.binarySearch(profile.distances, along);
        i = i >= 0 ? i : Math.max(0, -i - 2);
        double minX = Double.MAX_VALUE;
        double minZ = Double.MAX_VALUE;
        double maxX = -Double.MAX_VALUE;
        double maxZ = -Double.MAX_VALUE;
        int minY = Integer.MAX_VALUE;
        int maxY = Integer.MIN_VALUE;
        for (; i < route.poses.size() && profile.distances[i] <= along + distance; ++i) {
            Route.Pose pose = route.poses.get(i);
            minX = Math.min(minX, pose.x);
            minZ = Math.min(minZ, pose.z);
            maxX = Math.max(maxX, pose.x);
            maxZ = Math.max(maxZ, pose.z);
            minY = Math.min(minY, pose.y);
            maxY = Math.max(maxY, pose.y);
        }
        if (minY > maxY) {
            obstacles.clear();
            return;
        }
        double reach = placeShape.radius() + OBSTACLE_MARGIN;
        world.getObstaclesWithin(new Point3D(minX - reach, minY, minZ - reach), new Point3D(maxX + reach, maxY + placeShape.top - placeShape.bottom, maxZ + reach), player.getID(), vehicle, obstacles);
    }

    /**
     * Tells the player how the drive went, if summon debugging is on: where it stopped against where it should have,
     * for the reason, and how it drove on the way.  A drive that got stuck has no stop to tell of.
     */
    private void reportDrive(ISummonPlayer player, String reason, PathTracker.Command command, double speed) {
        if (driveReport == null) {
            return;
        }
        if (command != null) {
            double gap = vehicle.getArrivalGap() > 0 ? vehicle.getArrivalGap() : DEFAULT_ARRIVAL_GAP;
            player.debugMessage(driveReport.getStop(reason, command, vehicle, shape, player.getPosition(), vehicle.getArrivalAngle(), gap, speed));
        } else {
            player.debugMessage("Summon stopped: " + reason);
        }
        player.debugMessage(driveReport.getDrive(replans));
        driveReport = null;
    }

    private boolean onStuck(ISummonPlayer player) {
        reportDrive(player, phaseTicks > driveTimeout ? "took too long" : "stuck", null, getSpeed());
        //Hold it with the parking brake while it plans again, so it doesn't roll off where the plan sets off from on a
        //slope.  Setting off along the new route lets go of it.
        park();
        if (replans == 0 && phaseTicks <= driveTimeout) {
            ++replans;
            //Plan again from where it is, to wherever the player is now, routing round any stationary obstacles ahead.
            planCenter = player.getPosition().copy();
            frontAngle = getLookAngle(player);
            if (startPlanner(true)) {
                if (!obstacles.isEmpty()) {
                    planner.keepClear(obstacles, OBSTACLE_MARGIN);
                }
                setPhase(Phase.REPLAN);
                return false;
            }
        }
        return stuckFallback(player);
    }

    private boolean replan(ISummonPlayer player) {
        if (!planner.step(tickTime)) {
            return false;
        }
        reportPlanTimings(player);
        Route found = planner.getRoute();
        if (found == null || found.poses.size() < 2) {
            planner = null;
            return stuckFallback(player);
        }
        startRoute(player, found, null);
        return false;
    }

    /**
     * Brings a vehicle that's stuck to the player, unless it was close by to start with.  Where it goes is looked for
     * again now, rather than where planning found it had room, as the player may have moved, even onto that spot.
     */
    private boolean stuckFallback(ISummonPlayer player) {
        if (!driveOnly) {
            frontAngle = getLookAngle(player);
            startSpotSearch(player.getPosition(), SpotPurpose.STUCK);
            return false;
        }
        park();
        message(player, LanguageSystem.INTERACT_PHONE_STUCK);
        return true;
    }

    //-----FLYING-----

    /**
     * For aircraft that don't fly in (see {@link VehiclePhone#canFlyIn}).  Puts it straight on the ground near the player,
     * far enough out that none of it lands on them.
     */
    private boolean teleportAircraftToGround(ISummonPlayer player) {
        startSpotSearch(player.getPosition(), SpotPurpose.AIRCRAFT);
        return false;
    }

    /**
     * Starts working out how high to fly in: high enough to clear everything on the straight way in to the player, from
     * the summon distance in front of them if it's to be placed, or from where it is if it's nearby.
     */
    private boolean startFlight(ISummonPlayer player) {
        Point3D playerPosition = player.getPosition();
        Point3D from;
        if (driveOnly) {
            from = vehicle.getPosition();
            flightSpawn = null;
        } else {
            //Arrive from in front of the player.
            double distance = getSummonDistance();
            flightSpawn = new Point3D(playerPosition.x + Math.sin(frontAngle) * distance, 0, playerPosition.z + Math.cos(frontAngle) * distance);
            from = flightSpawn;
        }
        double height = shape.top - shape.bottom;
        corridor = new FlightCorridor(landingChecker.terrain, playerPosition.y, world.getMaxHeight(), CRUISE_CLEARANCE + height, getCorridorRadius(), getCorridorStride(), from.x, from.z, playerPosition.x, playerPosition.z);
        setPhase(Phase.PLAN_FLIGHT);
        return false;
    }

    /**How far either side of the straight way the aircraft flies to check, in blocks: wide enough for it at any heading.**/
    private double getCorridorRadius() {
        return shape.radius() + CORRIDOR_MARGIN;
    }

    /**How far apart the columns checked along the way it flies are, in blocks: see {@link #MAX_CORRIDOR_STRIDE}.**/
    private int getCorridorStride() {
        return Math.max(1, Math.min(MAX_CORRIDOR_STRIDE, (int) Math.floor(shape.side * 2)));
    }

    /**Carries on working out how high to fly, and sets off once it knows.**/
    private boolean planFlight(ISummonPlayer player) {
        if (!corridor.step(tickTime)) {
            return false;
        }
        //Fly with the bottom the clearance above the highest thing on the way.
        cruiseY = corridor.getFloor() + CRUISE_CLEARANCE - shape.bottom;
        corridor = null;
        if (driveOnly && !hasRoomToClimb()) {
            //Nearby under a roof.  It can't be teleported out, so it can't come.
            park();
            message(player, LanguageSystem.INTERACT_PHONE_NOROOMABOVE);
            return true;
        }
        if (driveOnly && vehicle.getTowedCount() > 0) {
            //Leave anything it's towing safely parked on the ground before taking off, as calls from afar do.
            vehicle.disconnectTowed();
            message(player, LanguageSystem.INTERACT_PHONE_TRAILERSLEFT);
        }
        vehicle.startEngines(true);
        //A new call takes over from any earlier one that left it in the sky.
        vehicle.clearHold();
        vehicle.setGearUp(true);
        vehicle.setParkingBrake(false);
        vehicle.setThrottle(0);
        if (!driveOnly) {
            flightSpawn.y = cruiseY;
            teleport(flightSpawn, yawTowards(flightSpawn, player.getPosition()), Phase.FLY_TO_PLAYER, LanguageSystem.INTERACT_PHONE_ONITSWAY);
        } else {
            message(player, LanguageSystem.INTERACT_PHONE_ONITSWAY);
            flyTo(new Point3D(vehicle.getPosition().x, cruiseY, vehicle.getPosition().z), FLY_SPEED * 0.5);
            setPhase(Phase.CLIMB);
        }
        return false;
    }

    /**
     * True if the aircraft has room to climb straight up from where it is to cruiseY: every block column it covers is
     * clear from just above the ground up to where its top will be.  One question of the world for each column.
     */
    private boolean hasRoomToClimb() {
        Point3D position = vehicle.getPosition();
        double climb = cruiseY - position.y;
        if (climb <= 0) {
            return true;
        }
        double ground = position.y - shape.groundOffset();
        int y = (int) Math.floor(ground);
        double above = ground - y;
        for (VehicleShape.Column column : shape.getFootprint(position.x, position.z, vehicle.getYaw())) {
            if (!landingChecker.terrain.isClear(column.x, y, column.z, above + Math.max(column.low, PoseChecker.PARKING_CLEARANCE), above + column.high + climb)) {
                return false;
            }
        }
        return true;
    }

    /**Flies the aircraft to the target at up to the speed, in blocks a tick, and notes it's where it's headed.**/
    private void flyTo(Point3D target, double speed) {
        flightTarget = target;
        vehicle.flyTo(target, speed);
    }

    /**
     * Checks the flight is getting closer to where it's headed, every {@link #FLIGHT_PROGRESS_INTERVAL} ticks, and
     * returns false if it's not, as something's in the way.  The target may move, following the player, but the flight
     * is far faster than them.  It doesn't count near the target, where it eases in and waits to finish turning, nor
     * coming down, which stops when it rests on something.
     */
    private boolean isGettingCloser(Point3D position) {
        double distance = position.distanceTo(flightTarget);
        if (distance < FLIGHT_NEAR_TARGET) {
            flightProgressTicks = 0;
            return true;
        }
        if (flightProgressTicks == 0) {
            flightProgressDistance = distance;
        }
        if (++flightProgressTicks < FLIGHT_PROGRESS_INTERVAL) {
            return true;
        }
        flightProgressTicks = 0;
        return flightProgressDistance - distance >= FLIGHT_MIN_PROGRESS;
    }

    /**
     * Something's in the flight's way.  The first time, climb {@link #FLIGHT_RETRY_CLIMB} higher from where it is and
     * carry on over the player from there, looking for somewhere to land again.  After that, give up as if it had run
     * out of time.
     */
    private boolean onFlightBlocked(ISummonPlayer player, Point3D position) {
        if (!flightRetried && cruiseY + FLIGHT_RETRY_CLIMB + shape.top < world.getMaxHeight()) {
            flightRetried = true;
            cruiseY += FLIGHT_RETRY_CLIMB;
            vehicle.setGearUp(true);
            flyTo(new Point3D(position.x, cruiseY, position.z), FLY_SPEED * 0.5);
            setPhase(Phase.CLIMB);
            return false;
        }
        return giveUpFlying(player);
    }

    /**
     * Stops flying the aircraft in, as it's taken too long or can't get through.  One from afar is held where it is
     * while somewhere on the ground by the player is found for it; one that was nearby is never teleported, so it's
     * left where it's got to.
     */
    private boolean giveUpFlying(ISummonPlayer player) {
        flightTimedOut = true;
        if (driveOnly) {
            return stopFlightWhereItIs(player);
        }
        flyTo(vehicle.getPosition().copy(), FLY_SPEED);
        frontAngle = getLookAngle(player);
        startSpotSearch(player.getPosition(), SpotPurpose.FLIGHT_TIMEOUT);
        return false;
    }

    /**
     * Ends a flight that's taken too long or can't get through without moving the aircraft: parked if it's on the ground, else held in the
     * air where it is until a player gets in.  For one that was nearby, which is never teleported.
     */
    private boolean stopFlightWhereItIs(ISummonPlayer player) {
        if (vehicle.hasWheelsDown()) {
            vehicle.stopFlight();
            vehicle.setGearUp(false);
            park();
        } else {
            vehicle.holdInAir();
            stopControls();
        }
        message(player, LanguageSystem.INTERACT_PHONE_FLIGHTSTOPPED);
        return true;
    }

    private boolean fly(ISummonPlayer player) {
        Point3D position = vehicle.getPosition();
        if (phase != Phase.DESCEND && !isGettingCloser(position)) {
            return onFlightBlocked(player, position);
        }
        switch (phase) {
            case CLIMB: {
                if (Math.abs(position.y - cruiseY) < 1) {
                    setPhase(Phase.FLY_TO_PLAYER);
                }
                break;
            }
            case FLY_TO_PLAYER: {
                //Follow the player as they move.
                Point3D target = new Point3D(player.getPosition().x, cruiseY, player.getPosition().z);
                if (phaseTicks == 1 || phaseTicks % 10 == 0) {
                    flyTo(target, FLY_SPEED);
                }
                if (horizontalDistance(position, target) < 1.5 && Math.abs(position.y - cruiseY) < 1) {
                    //Overhead.  Look for somewhere to land.
                    startLandingSearch(player);
                }
                break;
            }
            case FLY_TO_LANDING: {
                if (horizontalDistance(position, landingSpot) < 0.75) {
                    //If there isn't room to turn on the way down, finish turning up here first.
                    if (!landingTurnsOnWayDown && !isFacingLandingHeading()) {
                        break;
                    }
                    vehicle.setGearUp(false);
                    setPhase(Phase.DESCEND);
                    //Until it's facing its landing heading, only come down to just above the ground and wait there.
                    descentHeld = !isFacingLandingHeading();
                    flyTo(descentHeld ? getDescentHold() : getDescentTarget(), DESCEND_SPEED);
                }
                break;
            }
            case DESCEND: {
                if (settleTicks == 0 && waitForPlayerUnder(player, position)) {
                    break;
                }
                if (descentHeld) {
                    if (isFacingLandingHeading()) {
                        //Finished turning.  Carry on down.
                        descentHeld = false;
                        setPhase(Phase.DESCEND);
                        flyTo(getDescentTarget(), DESCEND_SPEED);
                    }
                    break;
                }
                double heightLeft = position.y - (landingSpot.y + shape.groundOffset());
                boolean wheelsDown = vehicle.hasWheelsDown();
                //If we've stopped sinking, we're resting on something.  Call that landed rather than hang there.
                boolean stalled = false;
                if (phaseTicks % 40 == 0) {
                    stalled = phaseTicks > 40 && lastDescentHeight - heightLeft < 0.1;
                    lastDescentHeight = heightLeft;
                }
                //Keep pressing down for a moment after first contact, so every wheel settles onto
                //the ground instead of the first one to touch holding the rest up.
                if ((wheelsDown || stalled || heightLeft < -0.5) && settleTicks == 0) {
                    settleTicks = SETTLE_TICKS;
                }
                if (settleTicks > 0 && --settleTicks == 0) {
                    vehicle.stopFlight();
                    park();
                    message(player, LanguageSystem.INTERACT_PHONE_LANDED);
                    return true;
                }
                break;
            }
            default:
                break;
        }
        return false;
    }

    /**
     * Holds the descent above any player or obstacle under where the aircraft is landing, and returns true while it's
     * held.  Once the area has been clear for {@link #PLAYER_CLEAR_TICKS}, it carries on down as it was.  The flight's
     * timeout still runs meanwhile, so something that stays put doesn't keep it up there for ever.
     */
    private boolean waitForPlayerUnder(ISummonPlayer caller, Point3D position) {
        double obstacleTop = getUnderLandingTop(caller, position);
        if (!Double.isNaN(obstacleTop)) {
            if (!waitingForPlayer) {
                waitingForPlayer = true;
                //Hold above the player or obstacle, or where it is if that's higher.
                double holdY = Math.max(position.y, obstacleTop + PLAYER_HEAD_CLEARANCE - shape.bottom);
                flyTo(new Point3D(landingSpot.x, holdY, landingSpot.z), DESCEND_SPEED);
            }
            playerClearTicks = 0;
            return true;
        }
        if (!waitingForPlayer) {
            return false;
        }
        if (++playerClearTicks < PLAYER_CLEAR_TICKS) {
            return true;
        }
        waitingForPlayer = false;
        //Start the descent's checks afresh, as it's been stopped, not resting on anything.
        setPhase(Phase.DESCEND);
        lastDescentHeight = Double.MAX_VALUE;
        flyTo(descentHeld ? getDescentHold() : getDescentTarget(), DESCEND_SPEED);
        return false;
    }

    /**
     * Returns the top Y of any player or obstacle under where the aircraft is landing (in a block column it covers
     * there, turned either the way it's facing or the way it'll land, between the ground and it), or NaN if clear.
     */
    private double getUnderLandingTop(ISummonPlayer caller, Point3D position) {
        double reach = shape.radius() + PLAYER_RADIUS + 1;
        Point3D min = new Point3D(landingSpot.x - reach, landingSpot.y - 1, landingSpot.z - reach);
        Point3D max = new Point3D(landingSpot.x + reach, position.y + shape.top, landingSpot.z + reach);
        List<Point3D> players = world.getPlayersWithin(min, max);
        world.getObstaclesWithin(min, max, caller.getID(), vehicle, obstacles);
        if (players.isEmpty() && obstacles.isEmpty()) {
            return Double.NaN;
        }
        shape.getFootprint(landingSpot.x, landingSpot.z, vehicle.getYaw(), PLAYER_RADIUS, landingFacing);
        shape.getFootprint(landingSpot.x, landingSpot.z, landingYaw, PLAYER_RADIUS, landingTarget);
        double highest = Double.NaN;
        for (Point3D player : players) {
            //Every block column the player stands in.
            if (overlapsFootprint(player.x - PLAYER_RADIUS, player.z - PLAYER_RADIUS, player.x + PLAYER_RADIUS, player.z + PLAYER_RADIUS)) {
                double top = Math.max(landingSpot.y + PLAYER_HEIGHT, player.y + PLAYER_HEIGHT);
                highest = Double.isNaN(highest) ? top : Math.max(highest, top);
            }
        }
        for (double[] box : obstacles) {
            if (overlapsFootprint(box[0], box[2], box[3], box[5])) {
                highest = Double.isNaN(highest) ? box[4] : Math.max(highest, box[4]);
            }
        }
        return highest;
    }

    private boolean overlapsFootprint(double minX, double minZ, double maxX, double maxZ) {
        int x0 = (int) Math.floor(minX);
        int x1 = (int) Math.floor(maxX);
        int z0 = (int) Math.floor(minZ);
        int z1 = (int) Math.floor(maxZ);
        for (int x = x0; x <= x1; ++x) {
            for (int z = z0; z <= z1; ++z) {
                if (covers(landingFacing, x, z) || covers(landingTarget, x, z)) {
                    return true;
                }
            }
        }
        return false;
    }

    private static boolean covers(VehicleShape.Columns footprint, int x, int z) {
        for (int i = 0; i < footprint.count; ++i) {
            if (footprint.x[i] == x && footprint.z[i] == z) {
                return true;
            }
        }
        return false;
    }

    private boolean isFacingLandingHeading() {
        return FlightAutopilot.isFacing(vehicle.getYaw(), landingYaw);
    }

    /**
     * Where the descent aims: a block below where the wheels meet the ground.  The flight eases off as it
     * nears its target, so aiming at the ground itself would crawl the last bit and stop short.  The ground
     * stops us; we finish when the wheels touch.
     */
    private Point3D getDescentTarget() {
        return new Point3D(landingSpot.x, landingSpot.y + shape.groundOffset() - LANDING_OVERSHOOT, landingSpot.z);
    }

    /**Where the descent waits for the aircraft to finish turning, just above the ground.**/
    private Point3D getDescentHold() {
        return new Point3D(landingSpot.x, landingSpot.y + shape.groundOffset() + LANDING_TURN_HOLD, landingSpot.z);
    }

    private void startLandingSearch(ISummonPlayer player) {
        setPhase(Phase.FIND_LANDING);
        landingCandidates.clear();
        Point3D center = player.getPosition();
        for (int dx = -LANDING_RADIUS; dx <= LANDING_RADIUS; dx += 2) {
            for (int dz = -LANDING_RADIUS; dz <= LANDING_RADIUS; dz += 2) {
                double distance = Math.hypot(dx, dz);
                //Not on top of the player.
                if (distance <= LANDING_RADIUS && distance > shape.radius() + 1.5) {
                    landingCandidates.add(new Point3D(Math.floor(center.x) + dx + 0.5, 0, Math.floor(center.z) + dz + 0.5));
                }
            }
        }
        //In front of the player first, then to the sides, then behind, and the nearest first in each.
        frontAngle = getLookAngle(player);
        landingCandidates.sort((a, b) -> {
            int sectorA = getSector(a.x - center.x, a.z - center.z);
            int sectorB = getSector(b.x - center.x, b.z - center.z);
            return sectorA != sectorB ? Integer.compare(sectorA, sectorB) : Double.compare(horizontalDistance(a, center), horizontalDistance(b, center));
        });
        landingIndex = 0;
    }

    private boolean findLanding(ISummonPlayer player) {
        long startTime = System.nanoTime();
        while (System.nanoTime() - startTime < tickTime) {
            if (landingIndex >= landingCandidates.size()) {
                //Nowhere to land.  Stay overhead until a player gets in.
                vehicle.holdInAir();
                stopControls();
                message(player, LanguageSystem.INTERACT_PHONE_HOVERING);
                return true;
            }
            Point3D spot = landingCandidates.get(landingIndex++);
            int x = (int) Math.floor(spot.x);
            int z = (int) Math.floor(spot.z);
            int groundY = getLandingGround(x, z);
            if (groundY == TerrainMap.NO_SURFACE) {
                continue;
            }
            //It has to be able to fly over to it at cruise height, too.
            Point3D position = vehicle.getPosition();
            if (!FlightCorridor.isLegClear(landingChecker.terrain, position.x, position.z, spot.x, spot.z, getCorridorRadius(), getCorridorStride(), cruiseY + shape.bottom, cruiseY + shape.top)) {
                continue;
            }
            //Land with the side its arrival angle says to the player if it fits, or else turned whichever way it does.
            double[] yaw = landingChecker.findLandingYaw(spot.x, groundY, spot.z, getArrivalYaw(spot, player.getPosition()), vehicle.getYaw(), cruiseY);
            if (yaw != null) {
                landingSpot = new Point3D(spot.x, groundY, spot.z);
                landingYaw = yaw[0];
                landingTurnsOnWayDown = yaw[1] == 1;
                //Start turning now, smoothly, as it flies over to the spot.
                vehicle.turnTo(landingYaw);
                flyTo(new Point3D(spot.x, cruiseY, spot.z), FLY_SPEED * 0.4);
                setPhase(Phase.FLY_TO_LANDING);
                return false;
            }
        }
        return false;
    }

    /**
     * Returns the height of the ground under the cruising aircraft in this column: on the first block down with a solid
     * top, or in the first with a low top that counts as ground, like a deck of bottom slabs over a drop (see
     * {@link TerrainMap#isLandGround}), or {@link TerrainMap#NO_SURFACE} if liquid comes first or there's none.  Whether
     * anything that isn't solid on top is in the way above it is for {@link PoseChecker#findLandingYaw} to say.
     */
    private int getLandingGround(int x, int z) {
        TerrainMap terrain = landingChecker.terrain;
        for (int y = (int) Math.floor(cruiseY); y > cruiseY - LANDING_SEARCH_DEPTH; --y) {
            if (terrain.isLiquid(x, y, z)) {
                return TerrainMap.NO_SURFACE;
            }
            if (terrain.isSolid(x, y, z)) {
                return y + 1;
            }
            if (terrain.isLowTop(x, y, z) && terrain.isLandGround(x, y, z)) {
                return y;
            }
        }
        return TerrainMap.NO_SURFACE;
    }

    /**
     * True if the player's under a roof: in the block column they're in and the eight round it, at least
     * {@link #INDOORS_MIN_COVERED} have something above head height, up to the top of the world, that would stop an
     * aircraft.  A lone block overhead, like a lamp or a sign arm, isn't a roof, but anything more is taken as one, as
     * landing on a roof over the player is worse than not coming.  One question of the world for each column.
     */
    private boolean isIndoors(ISummonPlayer player) {
        Point3D position = player.getPosition();
        int x = (int) Math.floor(position.x);
        int y = (int) Math.floor(position.y);
        int z = (int) Math.floor(position.z);
        double top = Math.min(world.getMaxHeight(), position.y + 256) - y;
        int covered = 0;
        for (int dx = -1; dx <= 1; ++dx) {
            for (int dz = -1; dz <= 1; ++dz) {
                if (!landingChecker.terrain.isClear(x + dx, y, z + dz, 2, top) && ++covered >= INDOORS_MIN_COVERED) {
                    return true;
                }
            }
        }
        return false;
    }

    //-----CONTROLS-----

    private void stopControls() {
        rememberDriving();
        vehicle.stopControls();
    }

    private void park() {
        rememberDriving();
        vehicle.park();
    }

    /**Makes whatever the vehicle is doing safe after a cancel.**/
    private void stopVehicle() {
        if (vehicle == null || !vehicle.isValid()) {
            return;
        }
        if (vehicle.isFlown()) {
            //Airborne.  Stay up where it is until a player gets in.
            vehicle.holdInAir();
            stopControls();
        } else {
            park();
        }
    }

    //-----HELPERS-----

    private static double horizontalDistance(Point3D a, Point3D b) {
        return Math.hypot(a.x - b.x, a.z - b.z);
    }

    private static double yawTowards(Point3D from, Point3D to) {
        return Math.toDegrees(Math.atan2(to.x - from.x, to.z - from.z));
    }

    private void message(ISummonPlayer player, LanguageEntry language) {
        player.message(language, name);
    }
}
