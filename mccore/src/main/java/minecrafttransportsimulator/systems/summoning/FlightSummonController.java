package minecrafttransportsimulator.systems.summoning;

import java.util.ArrayList;
import java.util.List;

import minecrafttransportsimulator.baseclasses.Point3D;
import minecrafttransportsimulator.systems.LanguageSystem;
import minecrafttransportsimulator.systems.navigation.FlightAutopilot;
import minecrafttransportsimulator.systems.navigation.FlightCorridor;
import minecrafttransportsimulator.systems.navigation.PoseChecker;
import minecrafttransportsimulator.systems.navigation.TerrainMap;
import minecrafttransportsimulator.systems.navigation.VehicleShape;
import minecrafttransportsimulator.systems.summoning.VehicleSummonJob.Phase;
import minecrafttransportsimulator.systems.summoning.VehicleSummonJob.SpotPurpose;

/**
 * Runs the aircraft fly-in and landing phases of a {@link VehicleSummonJob}: checking indoors, planning the flight
 * corridor, climbing, flying over the player, finding a landing spot, descending safely, and falling back when blocked
 * or out of time.
 *
 * @author HazedNapkin
 */
final class FlightSummonController {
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

    private final VehicleSummonJob job;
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
    /**Reusable footprint and obstacle buffers for checking whether anything is under the landing spot without allocating every tick.**/
    private final VehicleShape.Columns landingFacing = new VehicleShape.Columns();
    private final VehicleShape.Columns landingTarget = new VehicleShape.Columns();
    private final List<double[]> landingObstacles = new ArrayList<>();
    private double lastDescentHeight = Double.MAX_VALUE;
    /**How long the summon flight has been flying the aircraft in, in ticks, and whether it's given up, out of time or blocked.**/
    private int flightTicks;
    private boolean flightTimedOut;
    private int settleTicks;

    FlightSummonController(VehicleSummonJob job) {
        this.job = job;
    }

    /**The height the aircraft's origin flies at, for tests.**/
    double getCruiseY() {
        return cruiseY;
    }

    /**Resets per-phase flight progress tracking when the job changes phase.**/
    void onPhaseChanged() {
        flightProgressTicks = 0;
    }

    /**Holds an aircraft placed in the air at its spawn position from the moment it's spawned.**/
    void holdPlacedInAir() {
        flyTo(job.vehicle.getPosition().copy(), FLY_SPEED);
    }

    /**Ticks the overall flight timeout; returns true if the job is finished.**/
    boolean checkTimeout(ISummonPlayer player) {
        if (!flightTimedOut && ++flightTicks > FLIGHT_TIMEOUT) {
            return giveUpFlying(player);
        }
        return false;
    }

    /**Starts a fly-in call, or refuses if the player is under a roof.  Returns true if the job is finished.**/
    boolean start(ISummonPlayer player) {
        landingChecker = new PoseChecker(new TerrainMap(job.world.getTerrain()), job.shape);
        if (isIndoors(player)) {
            job.message(player, LanguageSystem.INTERACT_PHONE_INDOORS);
            job.releaseChunk();
            return true;
        }
        return startFlight(player);
    }

    /**
     * Starts working out how high to fly in: high enough to clear everything on the straight way in to the player, from
     * the summon distance in front of them if it's to be placed, or from where it is if it's nearby.
     */
    private boolean startFlight(ISummonPlayer player) {
        Point3D playerPosition = player.getPosition();
        Point3D from;
        if (job.driveOnly) {
            from = job.vehicle.getPosition();
            flightSpawn = null;
        } else {
            //Arrive from in front of the player.
            double distance = job.getSummonDistance();
            flightSpawn = new Point3D(playerPosition.x + Math.sin(job.frontAngle) * distance, 0, playerPosition.z + Math.cos(job.frontAngle) * distance);
            from = flightSpawn;
        }
        double height = job.shape.top - job.shape.bottom;
        corridor = new FlightCorridor(landingChecker.terrain, playerPosition.y, job.world.getMaxHeight(), CRUISE_CLEARANCE + height, getCorridorRadius(), getCorridorStride(), from.x, from.z, playerPosition.x, playerPosition.z);
        job.setPhase(Phase.PLAN_FLIGHT);
        return false;
    }

    /**How far either side of the straight way the aircraft flies to check, in blocks: wide enough for it at any heading.**/
    private double getCorridorRadius() {
        return job.shape.radius() + CORRIDOR_MARGIN;
    }

    /**How far apart the columns checked along the way it flies are, in blocks: see {@link #MAX_CORRIDOR_STRIDE}.**/
    private int getCorridorStride() {
        return Math.max(1, Math.min(MAX_CORRIDOR_STRIDE, (int) Math.floor(job.shape.side * 2)));
    }

    /**Carries on working out how high to fly, and sets off once it knows.**/
    boolean planFlight(ISummonPlayer player) {
        if (!corridor.step(job.tickTime)) {
            return false;
        }
        //Fly with the bottom the clearance above the highest thing on the way.
        cruiseY = corridor.getFloor() + CRUISE_CLEARANCE - job.shape.bottom;
        corridor = null;
        if (job.driveOnly && !hasRoomToClimb()) {
            //Nearby under a roof.  It can't be teleported out, so it can't come.
            job.park();
            job.message(player, LanguageSystem.INTERACT_PHONE_NOROOMABOVE);
            return true;
        }
        if (job.driveOnly && job.vehicle.getTowedCount() > 0) {
            //Leave anything it's towing safely parked on the ground before taking off, as calls from afar do.
            job.vehicle.disconnectTowed();
            job.message(player, LanguageSystem.INTERACT_PHONE_TRAILERSLEFT);
        }
        job.vehicle.startEngines(true);
        //A new call takes over from any earlier one that left it in the sky.
        job.vehicle.clearHold();
        job.vehicle.setGearUp(true);
        job.vehicle.setParkingBrake(false);
        job.vehicle.setThrottle(0);
        if (!job.driveOnly) {
            flightSpawn.y = cruiseY;
            job.teleport(flightSpawn, VehicleSummonJob.yawTowards(flightSpawn, player.getPosition()), Phase.FLY_TO_PLAYER, LanguageSystem.INTERACT_PHONE_ONITSWAY);
        } else {
            job.message(player, LanguageSystem.INTERACT_PHONE_ONITSWAY);
            flyTo(new Point3D(job.vehicle.getPosition().x, cruiseY, job.vehicle.getPosition().z), FLY_SPEED * 0.5);
            job.setPhase(Phase.CLIMB);
        }
        return false;
    }

    /**
     * True if the aircraft has room to climb straight up from where it is to cruiseY: every block column it covers is
     * clear from just above the ground up to where its top will be.  One question of the world for each column.
     */
    private boolean hasRoomToClimb() {
        Point3D position = job.vehicle.getPosition();
        double climb = cruiseY - position.y;
        if (climb <= 0) {
            return true;
        }
        double ground = position.y - job.shape.groundOffset();
        int y = (int) Math.floor(ground);
        double above = ground - y;
        for (VehicleShape.Column column : job.shape.getFootprint(position.x, position.z, job.vehicle.getYaw())) {
            if (!landingChecker.terrain.isClear(column.x, y, column.z, above + Math.max(column.low, PoseChecker.PARKING_CLEARANCE), above + column.high + climb)) {
                return false;
            }
        }
        return true;
    }

    /**Flies the aircraft to the target at up to the speed, in blocks a tick, and notes it's where it's headed.**/
    private void flyTo(Point3D target, double speed) {
        flightTarget = target;
        job.vehicle.flyTo(target, speed);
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
        if (!flightRetried && cruiseY + FLIGHT_RETRY_CLIMB + job.shape.top < job.world.getMaxHeight()) {
            flightRetried = true;
            cruiseY += FLIGHT_RETRY_CLIMB;
            job.vehicle.setGearUp(true);
            flyTo(new Point3D(position.x, cruiseY, position.z), FLY_SPEED * 0.5);
            job.setPhase(Phase.CLIMB);
            return false;
        }
        return giveUpFlying(player);
    }

    /**
     * Stops flying the aircraft in, as it's taken too long or can't get through.  One from afar is held where it is
     * while somewhere on the ground by the player is found for it; one that was nearby is never teleported, so it's
     * left where it's got to.
     */
    boolean giveUpFlying(ISummonPlayer player) {
        flightTimedOut = true;
        if (job.driveOnly) {
            return stopFlightWhereItIs(player);
        }
        flyTo(job.vehicle.getPosition().copy(), FLY_SPEED);
        job.frontAngle = VehicleSummonJob.getLookAngle(player);
        job.startSpotSearch(player.getPosition(), SpotPurpose.FLIGHT_TIMEOUT);
        return false;
    }

    /**
     * Ends a flight that's taken too long or can't get through without moving the aircraft: parked if it's on the ground, else held in the
     * air where it is until a player gets in.  For one that was nearby, which is never teleported.
     */
    boolean stopFlightWhereItIs(ISummonPlayer player) {
        if (job.vehicle.hasWheelsDown()) {
            job.vehicle.stopFlight();
            job.vehicle.setGearUp(false);
            job.park();
        } else {
            job.vehicle.holdInAir();
            job.stopControls();
        }
        job.message(player, LanguageSystem.INTERACT_PHONE_FLIGHTSTOPPED);
        return true;
    }

    boolean fly(ISummonPlayer player) {
        Point3D position = job.vehicle.getPosition();
        if (job.phase != Phase.DESCEND && !isGettingCloser(position)) {
            return onFlightBlocked(player, position);
        }
        switch (job.phase) {
            case CLIMB: {
                if (Math.abs(position.y - cruiseY) < 1) {
                    job.setPhase(Phase.FLY_TO_PLAYER);
                }
                break;
            }
            case FLY_TO_PLAYER: {
                //Follow the player as they move.
                Point3D target = new Point3D(player.getPosition().x, cruiseY, player.getPosition().z);
                if (job.phaseTicks == 1 || job.phaseTicks % 10 == 0) {
                    flyTo(target, FLY_SPEED);
                }
                if (VehicleSummonJob.horizontalDistance(position, target) < 1.5 && Math.abs(position.y - cruiseY) < 1) {
                    //Overhead.  Look for somewhere to land.
                    startLandingSearch(player);
                }
                break;
            }
            case FLY_TO_LANDING: {
                if (VehicleSummonJob.horizontalDistance(position, landingSpot) < 0.75) {
                    //If there isn't room to turn on the way down, finish turning up here first.
                    if (!landingTurnsOnWayDown && !isFacingLandingHeading()) {
                        break;
                    }
                    job.vehicle.setGearUp(false);
                    job.setPhase(Phase.DESCEND);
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
                        job.setPhase(Phase.DESCEND);
                        flyTo(getDescentTarget(), DESCEND_SPEED);
                    }
                    break;
                }
                double heightLeft = position.y - (landingSpot.y + job.shape.groundOffset());
                boolean wheelsDown = job.vehicle.hasWheelsDown();
                //If we've stopped sinking, we're resting on something.  Call that landed rather than hang there.
                boolean stalled = false;
                if (job.phaseTicks % 40 == 0) {
                    stalled = job.phaseTicks > 40 && lastDescentHeight - heightLeft < 0.1;
                    lastDescentHeight = heightLeft;
                }
                //Keep pressing down for a moment after first contact, so every wheel settles onto
                //the ground instead of the first one to touch holding the rest up.
                if ((wheelsDown || stalled || heightLeft < -0.5) && settleTicks == 0) {
                    settleTicks = SETTLE_TICKS;
                }
                if (settleTicks > 0 && --settleTicks == 0) {
                    job.vehicle.stopFlight();
                    job.park();
                    job.message(player, LanguageSystem.INTERACT_PHONE_LANDED);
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
                double holdY = Math.max(position.y, obstacleTop + PLAYER_HEAD_CLEARANCE - job.shape.bottom);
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
        job.setPhase(Phase.DESCEND);
        lastDescentHeight = Double.MAX_VALUE;
        flyTo(descentHeld ? getDescentHold() : getDescentTarget(), DESCEND_SPEED);
        return false;
    }

    /**
     * Returns the top Y of any player or obstacle under where the aircraft is landing (in a block column it covers
     * there, turned either the way it's facing or the way it'll land, between the ground and it), or NaN if clear.
     */
    private double getUnderLandingTop(ISummonPlayer caller, Point3D position) {
        double reach = job.shape.radius() + VehicleSummonJob.PLAYER_RADIUS + 1;
        Point3D min = new Point3D(landingSpot.x - reach, landingSpot.y - 1, landingSpot.z - reach);
        Point3D max = new Point3D(landingSpot.x + reach, position.y + job.shape.top, landingSpot.z + reach);
        List<Point3D> players = job.world.getPlayersWithin(min, max);
        job.world.getObstaclesWithin(min, max, caller.getID(), job.vehicle, landingObstacles);
        if (players.isEmpty() && landingObstacles.isEmpty()) {
            return Double.NaN;
        }
        job.shape.getFootprint(landingSpot.x, landingSpot.z, job.vehicle.getYaw(), VehicleSummonJob.PLAYER_RADIUS, landingFacing);
        job.shape.getFootprint(landingSpot.x, landingSpot.z, landingYaw, VehicleSummonJob.PLAYER_RADIUS, landingTarget);
        double highest = Double.NaN;
        for (Point3D player : players) {
            //Every block column the player stands in.
            if (overlapsFootprint(player.x - VehicleSummonJob.PLAYER_RADIUS, player.z - VehicleSummonJob.PLAYER_RADIUS, player.x + VehicleSummonJob.PLAYER_RADIUS, player.z + VehicleSummonJob.PLAYER_RADIUS)) {
                double top = Math.max(landingSpot.y + VehicleSummonJob.PLAYER_HEIGHT, player.y + VehicleSummonJob.PLAYER_HEIGHT);
                highest = Double.isNaN(highest) ? top : Math.max(highest, top);
            }
        }
        for (double[] box : landingObstacles) {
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
        return FlightAutopilot.isFacing(job.vehicle.getYaw(), landingYaw);
    }

    /**
     * Where the descent aims: a block below where the wheels meet the ground.  The flight eases off as it
     * nears its target, so aiming at the ground itself would crawl the last bit and stop short.  The ground
     * stops us; we finish when the wheels touch.
     */
    private Point3D getDescentTarget() {
        return new Point3D(landingSpot.x, landingSpot.y + job.shape.groundOffset() - LANDING_OVERSHOOT, landingSpot.z);
    }

    /**Where the descent waits for the aircraft to finish turning, just above the ground.**/
    private Point3D getDescentHold() {
        return new Point3D(landingSpot.x, landingSpot.y + job.shape.groundOffset() + LANDING_TURN_HOLD, landingSpot.z);
    }

    private void startLandingSearch(ISummonPlayer player) {
        job.setPhase(Phase.FIND_LANDING);
        landingCandidates.clear();
        Point3D center = player.getPosition();
        for (int dx = -LANDING_RADIUS; dx <= LANDING_RADIUS; dx += 2) {
            for (int dz = -LANDING_RADIUS; dz <= LANDING_RADIUS; dz += 2) {
                double distance = Math.hypot(dx, dz);
                //Not on top of the player.
                if (distance <= LANDING_RADIUS && distance > job.shape.radius() + 1.5) {
                    landingCandidates.add(new Point3D(Math.floor(center.x) + dx + 0.5, 0, Math.floor(center.z) + dz + 0.5));
                }
            }
        }
        //In front of the player first, then to the sides, then behind, and the nearest first in each.
        job.frontAngle = VehicleSummonJob.getLookAngle(player);
        landingCandidates.sort((a, b) -> {
            int sectorA = job.getSector(a.x - center.x, a.z - center.z);
            int sectorB = job.getSector(b.x - center.x, b.z - center.z);
            return sectorA != sectorB ? Integer.compare(sectorA, sectorB) : Double.compare(VehicleSummonJob.horizontalDistance(a, center), VehicleSummonJob.horizontalDistance(b, center));
        });
        landingIndex = 0;
    }

    boolean findLanding(ISummonPlayer player) {
        long startTime = System.nanoTime();
        while (System.nanoTime() - startTime < job.tickTime) {
            if (landingIndex >= landingCandidates.size()) {
                //Nowhere to land.  Stay overhead until a player gets in.
                job.vehicle.holdInAir();
                job.stopControls();
                job.message(player, LanguageSystem.INTERACT_PHONE_HOVERING);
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
            Point3D position = job.vehicle.getPosition();
            if (!FlightCorridor.isLegClear(landingChecker.terrain, position.x, position.z, spot.x, spot.z, getCorridorRadius(), getCorridorStride(), cruiseY + job.shape.bottom, cruiseY + job.shape.top)) {
                continue;
            }
            //Land with the side its arrival angle says to the player if it fits, or else turned whichever way it does.
            double[] yaw = landingChecker.findLandingYaw(spot.x, groundY, spot.z, job.getArrivalYaw(spot, player.getPosition()), job.vehicle.getYaw(), cruiseY);
            if (yaw != null) {
                landingSpot = new Point3D(spot.x, groundY, spot.z);
                landingYaw = yaw[0];
                landingTurnsOnWayDown = yaw[1] == 1;
                //Start turning now, smoothly, as it flies over to the spot.
                job.vehicle.turnTo(landingYaw);
                flyTo(new Point3D(spot.x, cruiseY, spot.z), FLY_SPEED * 0.4);
                job.setPhase(Phase.FLY_TO_LANDING);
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
        double top = Math.min(job.world.getMaxHeight(), position.y + 256) - y;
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
}
