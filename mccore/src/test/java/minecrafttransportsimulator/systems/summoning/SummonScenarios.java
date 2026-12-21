package minecrafttransportsimulator.systems.summoning;

import java.lang.management.ManagementFactory;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Random;

import minecrafttransportsimulator.baseclasses.Point3D;
import minecrafttransportsimulator.baseclasses.RotationMatrix;
import minecrafttransportsimulator.systems.navigation.CountingTerrain;
import minecrafttransportsimulator.systems.navigation.FakeTerrain;
import minecrafttransportsimulator.systems.navigation.Medium;
import minecrafttransportsimulator.systems.navigation.PoseChecker;
import minecrafttransportsimulator.systems.navigation.Route;
import minecrafttransportsimulator.systems.navigation.TerrainMap;
import minecrafttransportsimulator.systems.navigation.Trailer;
import minecrafttransportsimulator.systems.navigation.VehicleKinematics;
import minecrafttransportsimulator.systems.navigation.VehicleShape;

/**
 * The vehicles and places summon tests share, and how a summon is planned for one of each, so every test measures
 * the same things the same way.  Add a vehicle or a place here and the sweep, the scorecard and the invariants all
 * pick it up.
 *
 * @author HazedNapkin
 */
final class SummonScenarios {
    private SummonScenarios() {
    }

    /**A kind of vehicle to summon: its shape, how it steers, and how it speeds up and stops.**/
    static final class Vehicle {
        final String name;
        final VehicleShape shape;
        final VehicleKinematics kinematics;
        final SimVehicle.Spec dynamics;
        /**True if it's only summoned at places that name it, as it's there to show one thing.**/
        final boolean onlyWhereNamed;
        /**What it drives on: land, water or both.**/
        final Medium medium;
        /**What it tows, or null if nothing.  Its shape is then the vehicle's alone.**/
        final Trailer trailer;
        /**Its shape with anything it tows lined up behind, as where it pulls up and sets off must have room for.**/
        final VehicleShape placeShape;

        /**
         * A box of a vehicle, length by width by height, its middle centerZ ahead of its origin, with a wheel near each
         * corner, wheelbase apart, that steers with the wheelbase and climbs a block.
         */
        Vehicle(String name, double length, double width, double height, double centerZ, double wheelbase, SimVehicle.Spec dynamics) {
            this(name, length, width, height, centerZ, wheelbase, dynamics, VehicleKinematics.MAX_PLANNED_UP, false);
        }

        /**Like the other, but climbing maxUp blocks, and summoned everywhere or only at places that name it.**/
        Vehicle(String name, double length, double width, double height, double centerZ, double wheelbase, SimVehicle.Spec dynamics, int maxUp, boolean onlyWhereNamed) {
            this(name, length, width, height, centerZ, wheelbase, dynamics, maxUp, onlyWhereNamed, Medium.LAND);
        }

        /**Like the other, but driving on the medium.  Its wheels are whatever it rests on, like a boat's pontoons.**/
        Vehicle(String name, double length, double width, double height, double centerZ, double wheelbase, SimVehicle.Spec dynamics, int maxUp, boolean onlyWhereNamed, Medium medium) {
            this.name = name;
            this.medium = medium;
            this.dynamics = dynamics;
            this.onlyWhereNamed = onlyWhereNamed;
            double radius = width / 2;
            int boxes = Math.max(1, (int) Math.ceil(length / width));
            List<double[]> raw = new ArrayList<>();
            for (int i = 0; i < boxes; ++i) {
                double z = boxes == 1 ? 0 : -length / 2 + radius + (length - width) * i / (boxes - 1);
                raw.add(new double[] { 0, 0.3 + (height - 0.3) / 2, centerZ + z, radius, (height - 0.3) / 2 });
            }
            double wheelX = Math.max(0.1, width / 2 - 0.25);
            List<double[]> wheels = Arrays.asList(new double[] { wheelX, 0.3, centerZ + wheelbase / 2, 0.25, 0.3 }, new double[] { -wheelX, 0.3, centerZ + wheelbase / 2, 0.25, 0.3 }, new double[] { wheelX, 0.3, centerZ - wheelbase / 2, 0.25, 0.3 }, new double[] { -wheelX, 0.3, centerZ - wheelbase / 2, 0.25, 0.3 });
            this.shape = VehicleShape.of(raw, wheels);
            this.kinematics = new VehicleKinematics(wheelbase, 0.35, 0, false, maxUp);
            this.trailer = null;
            this.placeShape = shape;
        }

        /**
         * The vehicle towing a trailer the length by width by height, with its axle in the middle, its hookup hookup
         * blocks ahead of that, hitched hitch blocks behind the vehicle's origin.  It speeds up and stops by the dynamics.
         */
        Vehicle(String name, Vehicle tow, double length, double width, double height, double hookup, double hitch, SimVehicle.Spec dynamics) {
            this.name = name;
            this.medium = tow.medium;
            this.dynamics = dynamics;
            this.onlyWhereNamed = false;
            this.shape = tow.shape;
            this.kinematics = tow.kinematics;
            this.trailer = new Trailer(new Vehicle(name + "-trailer", length, width, height, 0, 1, dynamics).shape, 0, -hitch, 0, hookup, false, 0);
            this.placeShape = shape.withTrailer(trailer);
        }
    }

    /**
     * The vehicles.  How each speeds up and stops is a stand-in for MTS's physics, not taken from it: a spread from
     * nippy with strong brakes to heavy and slow to respond, all able to do what the drive plans on.  Vehicles that
     * can't are tried on their own, in the scorecard's stops.
     */
    static List<Vehicle> vehicles() {
        return Arrays.asList(
                new Vehicle("car", 4.2, 1.9, 1.5, 0, 2.6, new SimVehicle.Spec().power(3.5).brakes(7).lag(0.15).drag(0.3)),
                new Vehicle("bus", 11, 2.5, 3, 0, 6, new SimVehicle.Spec().power(1.5).brakes(4.5).lag(0.4).drag(0.25)),
                new Vehicle("bike", 2, 0.8, 1.4, 0, 1.4, new SimVehicle.Spec().power(5).brakes(8).lag(0.1).drag(0.4)),
                //Tracked vehicles skid steer, which MTS treats as a wheelbase of 1.
                new Vehicle("tank", 6, 3.2, 2.4, 0, 1, new SimVehicle.Spec().power(2.2).brakes(4.5).lag(0.4).drag(0.5)),
                new Vehicle("truck", 7, 2.4, 3, 2.1, 4.2, new SimVehicle.Spec().power(1.4).brakes(4).lag(0.5).drag(0.2)),
                //A car whose wheels can't climb a block, only summoned where a place names it.
                new Vehicle("lowcar", 4.2, 1.9, 1.5, 0, 2.6, new SimVehicle.Spec().power(3.5).brakes(7).lag(0.15).drag(0.3), 0, true),
                //A boat, only on water, and an amphibious car, on both, only summoned where a place names them.  Their
                //numbers are stand-ins too: water stops a boat weakly but slows it coasting more than air, and its engine
                //takes a while to bite.  The boat steers about its propeller as MTS does, so its wheelbase is the span
                //from that to its bow, and it climbs nothing, being aground out of the water.
                new Vehicle("boat", 6, 2.4, 1.8, 0, 3.4, new SimVehicle.Spec().power(2).brakes(1.2).lag(0.5).drag(0.6), 0, true, Medium.WATER),
                new Vehicle("amphib", 4.8, 2.2, 2, 0, 2.8, new SimVehicle.Spec().power(2.5).brakes(4).lag(0.3).drag(0.45), VehicleKinematics.MAX_PLANNED_UP, true, Medium.AMPHIBIOUS),
                //The car towing a box trailer on a drawbar, which slows it and makes it stop worse, as a trailer's mass does
                //in MTS, whose own brakes don't count while it's towed.
                new Vehicle("cartrailer", CAR, 3.5, 1.9, 1.8, 3, 2.4, new SimVehicle.Spec().power(2.5).brakes(5).lag(0.2).drag(0.3)));
    }

    /**The car, which the car with a trailer tows with.**/
    private static final Vehicle CAR = new Vehicle("car", 4.2, 1.9, 1.5, 0, 2.6, new SimVehicle.Spec().power(3.5).brakes(7).lag(0.15).drag(0.3));

    static Vehicle vehicle(String name) {
        for (Vehicle vehicle : vehicles()) {
            if (vehicle.name.equals(name)) {
                return vehicle;
            }
        }
        throw new IllegalArgumentException(name);
    }

    /**A place to summon to, with the player standing at the origin, looking along +Z.**/
    static final class Place {
        final String name;
        final FakeTerrain terrain;
        final Point3D player;
        /**True if there's plenty of room, so every vehicle should find a route.**/
        final boolean roomy;
        /**Where the vehicle already is, if it sets off from there rather than being placed, or null.**/
        Route.Pose start;
        /**The vehicles to summon here, or null for all of them.**/
        List<String> only;
        /**True if the vehicles skid steer, so turn on the spot rather than backing up.**/
        boolean skidSteer;

        Place(String name, FakeTerrain terrain, double playerY, boolean roomy) {
            this.name = name;
            this.terrain = terrain;
            this.player = new Point3D(0.5, playerY, 0.5);
            this.roomy = roomy;
        }

        /**Makes the vehicle set off from where it is, for only the vehicles named.**/
        Place from(Route.Pose start, String... only) {
            this.start = start;
            return only(only);
        }

        /**Summons only the vehicles named here.**/
        Place only(String... only) {
            this.only = Arrays.asList(only);
            return this;
        }

        /**Makes the vehicles skid steer.**/
        Place skidSteering() {
            skidSteer = true;
            return this;
        }

        boolean summons(Vehicle vehicle) {
            return only == null ? !vehicle.onlyWhereNamed : only.contains(vehicle.name);
        }
    }

    static List<Place> places() {
        List<Place> places = new ArrayList<>();
        places.add(new Place("flat", FakeTerrain.flat(80), 0, true));

        //A hill stepping up a block every 4 blocks in towards the player, 4 steps high.
        FakeTerrain hill = FakeTerrain.flat(80);
        for (int step = 0; step < 4; ++step) {
            int edge = 24 - 4 * step;
            hill.fill(-edge, step, -edge, edge, step, edge);
        }
        places.add(new Place("hill", hill, 4, true));

        //A town of 8 block square buildings 5 high, with 6 block wide streets, the player at a crossroads.
        FakeTerrain town = FakeTerrain.flat(80);
        for (int x = -84; x <= 80; x += 14) {
            for (int z = -84; z <= 80; z += 14) {
                town.fill(x + 3, 0, z + 3, x + 10, 4, z + 10);
            }
        }
        places.add(new Place("town", town, 0, false));

        //A forest of single trunks, kept off the player.
        FakeTerrain forest = FakeTerrain.flat(80);
        Random random = new Random(7);
        for (int i = 0; i < 500; ++i) {
            int x = random.nextInt(121) - 60;
            int z = random.nextInt(121) - 60;
            if (Math.abs(x) > 3 || Math.abs(z) > 3) {
                forest.fill(x, 0, z, x, 4, z);
            }
        }
        places.add(new Place("forest", forest, 0, false));

        //Walls 12 out all round the player, with one gap on the +X side.
        places.add(new Place("yard", FakeTerrain.flat(80).fill(-12, 0, -12, 12, 2, -12).fill(-12, 0, 12, 12, 2, 12).fill(-12, 0, -12, -12, 2, 12).fill(12, 0, -12, 12, 2, -4).fill(12, 0, 4, 12, 2, 12), 0, false));

        //The player at the closed end of a short passage, with vehicles placed to drive in.
        places.add(new Place("passage", passage(), 0, false));

        //A lane of dirt path, a sixteenth short of full blocks, between hedges, with the player standing on it.
        places.add(new Place("pathlane", pathLane(), -1 / 16D, false));

        //The player on an island, with a bridge of bottom slabs with nothing under it the only way over.
        places.add(new Place("slabbridge", slabBridge(), 0, false));

        //A kerb a block high 12 out all round the player, with one gap on the +X side, for a car that climbs it and one that can't.
        places.add(new Place("kerbyard", FakeTerrain.flat(80).fill(-12, 0, -12, 12, 0, -12).fill(-12, 0, 12, 12, 0, 12).fill(-12, 0, -12, -12, 0, 12).fill(12, 0, -12, 12, 0, -4).fill(12, 0, 4, 12, 0, 12), 0, true).only("car", "lowcar"));

        //Water, for boats, amphibious vehicles, and a car that has to stay on land: the player on the shore of a lake 5
        //blocks from its edge, on the bank of a river 3 blocks from it, at the end of a jetty in a harbour, and on an island.
        places.add(new Place("lakeshore", lakeShore(), 0, true).only("boat", "amphib", "car"));
        places.add(new Place("river", river(), 0, false).only("boat", "amphib", "car"));
        places.add(new Place("harbour", harbour(), 0, false).only("boat", "amphib"));
        places.add(new Place("island", island(), 0, false).only("boat", "amphib"));

        //Vehicles already nearby: in the open, nosed into an alley, in a street too narrow to turn round in, and out in
        //the open coming to a player at the end of a short passage.
        places.add(new Place("open", FakeTerrain.flat(80), 0, true).from(new Route.Pose(-14.5, 0, 16.5, 90, 0), "car", "bus", "tank"));
        places.add(new Place("alley", RoutePlannerTest.alley(), 0, true).from(new Route.Pose(-27.5, 0, 17, -90, 0), "car"));
        places.add(new Place("street", RoutePlannerTest.narrowStreet(), 0, true).from(new Route.Pose(-40.5, 0, 14.5, -90, 0), "car"));
        places.add(new Place("cramped", passage(), 0, true).from(new Route.Pose(0.5, 0, 34.5, 0, 0), "car", "bike"));

        //Skid steering vehicles nosed into a bay too narrow to turn round in, and out in the open.
        places.add(new Place("bay", FakeTerrain.flat(80).fill(-31, 0, 13, -14, 2, 13).fill(-31, 0, 21, -14, 2, 21).fill(-31, 0, 13, -31, 2, 21), 0, true).from(new Route.Pose(-26.5, 0, 17.5, -90, 0), "car", "bike").skidSteering());
        places.add(new Place("skidopen", FakeTerrain.flat(80), 0, true).from(new Route.Pose(-14.5, 0, 16.5, -90, 0), "car", "tank").skidSteering());
        return places;
    }

    /**A passage 7 blocks wide and 14 long, closed behind the player at the origin, opening out along +Z onto flat ground.**/
    static FakeTerrain passage() {
        return FakeTerrain.flat(80).fill(-4, 0, -3, -4, 3, 12).fill(4, 0, -3, 4, 3, 12).fill(-4, 0, -3, 4, 3, -3);
    }

    /**A lane of dirt path 7 blocks wide along Z through the origin, between hedges 3 high from 40 blocks out one way to 40 the other.**/
    static FakeTerrain pathLane() {
        return FakeTerrain.flat(80).fillPartial(-3, -1, -80, 3, -1, 80, 15).fill(-4, 0, -40, -4, 2, 40).fill(4, 0, -40, 4, 2, 40);
    }

    /**
     * An island 21 blocks across round the origin, joined along +Z to land from 13 blocks out by a bridge of bottom
     * slabs 7 wide, with nothing under it or round the island.  The slabs are at ground level, so half a block up.
     */
    static FakeTerrain slabBridge() {
        return new FakeTerrain().fill(-10, -1, -10, 10, -1, 4).fillPartial(-3, 0, 5, 3, 0, 12, 8).fill(-80, -1, 13, 80, -1, 80);
    }

    /**Flat ground with a lake 3 deep from x = 6 on, its top level with the ground.**/
    static FakeTerrain lakeShore() {
        return FakeTerrain.flat(80).fillWater(6, -3, -80, 80, -1, 80);
    }

    /**
     * A river 12 wide along Z from x = 4, its top a block below its banks, with a tree every 6 blocks along the far bank
     * and a wall 2 high along the near bank from z = 8 on, leaving the bank by the player open.
     */
    static FakeTerrain river() {
        FakeTerrain terrain = FakeTerrain.flat(80).clear(4, -1, -80, 15, -1, 80).fillWater(4, -4, -80, 15, -2, 80).fill(2, 0, 8, 2, 1, 80);
        for (int z = -78; z <= 78; z += 6) {
            terrain.fill(17, 0, z, 17, 4, z);
        }
        return terrain;
    }

    /**
     * A harbour: the sea from z = -12 on, with a jetty 3 wide at ground level running out along +Z to the player at
     * its end, at the origin, and a harbour wall 3 high along x = 12 from the shore to 12 blocks past them.
     */
    static FakeTerrain harbour() {
        return FakeTerrain.flat(80).fillWater(-80, -3, -12, 80, -1, 80).fill(-1, -1, -12, 1, -1, 1).fill(12, -1, -12, 12, 2, 12);
    }

    /**An island 21 blocks across round the origin, in a lake that reaches as far as the place.**/
    static FakeTerrain island() {
        return FakeTerrain.flat(80).fillWater(-80, -3, -80, 80, -1, -11).fillWater(-80, -3, 11, 80, -1, 80).fillWater(-80, -3, -10, -11, -1, 10).fillWater(11, -3, -10, 80, -1, 10);
    }

    /**
     * A made-up place from the seed, the same every time for the same seed: flat ground scattered with buildings,
     * walls, pillars and platforms a block high to drive up onto, all kept a little off the player at the origin.
     * These are for finding what nobody thought to write a place for.
     */
    static Place fuzz(long seed) {
        Random random = new Random(seed);
        FakeTerrain terrain = FakeTerrain.flat(80);
        for (int i = random.nextInt(4); i > 0; --i) {
            //Platforms go in first, so what's built after stands on or beside them.
            fillClear(terrain, random, 8 + random.nextInt(10), 8 + random.nextInt(10), 0, 0);
        }
        for (int i = 5 + random.nextInt(25); i > 0; --i) {
            fillClear(terrain, random, 2 + random.nextInt(7), 2 + random.nextInt(7), 0, 3);
        }
        for (int i = random.nextInt(8); i > 0; --i) {
            boolean alongX = random.nextBoolean();
            fillClear(terrain, random, alongX ? 6 + random.nextInt(20) : 1, alongX ? 1 : 6 + random.nextInt(20), 0, 2);
        }
        for (int i = random.nextInt(120); i > 0; --i) {
            fillClear(terrain, random, 1, 1, 0, 4);
        }
        return new Place("fuzz" + seed, terrain, 0, false);
    }

    /**Fills a box of the size somewhere at random, from y bottom to top, unless it'd come within 5 blocks of the player.**/
    private static void fillClear(FakeTerrain terrain, Random random, int sizeX, int sizeZ, int bottom, int top) {
        int x = random.nextInt(121) - 60;
        int z = random.nextInt(121) - 60;
        if (x > 5 || x + sizeX < -5 || z > 5 || z + sizeZ < -5) {
            terrain.fill(x, bottom, z, x + sizeX - 1, top, z + sizeZ - 1);
        }
    }

    /**How the summon job sets planning up for the vehicle at the place.**/
    static RoutePlanner.Settings settings(Place place, Vehicle vehicle) {
        return settings(place, vehicle, getCruiseSpeed());
    }

    /**As {@link #settings(Place, Vehicle)}, for a vehicle driving in at the cruise speed, in m/s, as it does arriving in a skid.**/
    static RoutePlanner.Settings settings(Place place, Vehicle vehicle, double cruiseSpeed) {
        RoutePlanner.Settings settings = new RoutePlanner.Settings();
        settings.cruiseSpeed = cruiseSpeed;
        settings.turnRadius = VehicleSummonJob.TURN_RADIUS_MARGIN * vehicle.kinematics.getTurnRadius(VehicleSummonJob.TURN_SPEED);
        settings.allowReverse = place.start != null && !place.skidSteer;
        settings.allowPivot = place.skidSteer;
        settings.trailer = vehicle.trailer;
        return settings;
    }

    /**The speed vehicles drive in at unless they say otherwise, in m/s.**/
    static double getCruiseSpeed() {
        return VehicleSummonJob.DEFAULT_SUMMON_SPEED / 3.6;
    }

    /**A summon planned, and what planning it took.**/
    static final class Plan {
        RoutePlanner planner;
        RoutePlanner.Settings settings;
        /**The route, or null if none was found.**/
        Route route;
        CountingTerrain counter;
        double millis;
        /**How many slices planning took, and the longest any took, in milliseconds.**/
        int slices;
        double worstSliceMillis;
        /**Memory planning allocated, in bytes, or -1 if this JVM can't say.**/
        long allocatedBytes;
    }

    /**
     * Plans the summon of the vehicle at the place, in slices of sliceNanos as the summon manager gives it, or all at
     * once for {@link Long#MAX_VALUE}.  What it finds mustn't depend on the slices.
     */
    static Plan plan(Place place, Vehicle vehicle, long sliceNanos) {
        return plan(place, vehicle, sliceNanos, getCruiseSpeed());
    }

    /**As {@link #plan(Place, Vehicle, long)}, for a vehicle driving in at the cruise speed, in m/s.**/
    static Plan plan(Place place, Vehicle vehicle, long sliceNanos, double cruiseSpeed) {
        Plan plan = new Plan();
        plan.settings = settings(place, vehicle, cruiseSpeed);
        plan.counter = new CountingTerrain(place.terrain);
        long allocatedBefore = getAllocatedBytes();
        long start = System.nanoTime();
        plan.planner = new RoutePlanner(new PoseChecker(new TerrainMap(plan.counter, vehicle.medium), vehicle.shape), vehicle.kinematics, plan.settings, place.player, 0);
        if (place.start != null) {
            plan.planner.setStart(place.start.x, place.start.y, place.start.z, place.start.yaw);
        }
        boolean done = false;
        while (!done) {
            long sliceStart = System.nanoTime();
            done = plan.planner.step(sliceNanos);
            plan.worstSliceMillis = Math.max(plan.worstSliceMillis, (System.nanoTime() - sliceStart) / 1e6);
            ++plan.slices;
        }
        plan.millis = (System.nanoTime() - start) / 1e6;
        long allocatedAfter = getAllocatedBytes();
        plan.allocatedBytes = allocatedBefore >= 0 && allocatedAfter >= 0 ? allocatedAfter - allocatedBefore : -1;
        plan.route = plan.planner.getRoute();
        return plan;
    }

    /**
     * Plans the way for a vehicle at the place, on its way in and at the pose on its route, to where its player has
     * moved to, as the summon job does to follow them: from that pose, only driving forward, all at once.
     */
    static Plan planFollow(Place place, Vehicle vehicle, Route.Pose from, Point3D player) {
        Plan plan = new Plan();
        plan.settings = settings(place, vehicle);
        plan.settings.allowReverse = false;
        plan.settings.allowPivot = false;
        plan.counter = new CountingTerrain(place.terrain);
        long allocatedBefore = getAllocatedBytes();
        long start = System.nanoTime();
        plan.planner = new RoutePlanner(new PoseChecker(new TerrainMap(plan.counter, vehicle.medium), vehicle.shape), vehicle.kinematics, plan.settings, player, 0);
        plan.planner.setStart(from.x, from.y, from.z, from.yaw);
        plan.planner.finish();
        plan.millis = (System.nanoTime() - start) / 1e6;
        plan.slices = 1;
        long allocatedAfter = getAllocatedBytes();
        plan.allocatedBytes = allocatedBefore >= 0 && allocatedAfter >= 0 ? allocatedAfter - allocatedBefore : -1;
        plan.route = plan.planner.getRoute();
        return plan;
    }

    /**
     * How many of the gaps between the route's poses the vehicle doesn't fit somewhere in, checked every eighth of a
     * block.  Planning only checks it fits at the poses, half a block apart, so a corner of it can brush through a
     * block between two of them.  Between poses at different heights it may be at either, as the step could be anywhere.
     */
    static int countMisfitsBetweenPoses(Place place, Vehicle vehicle, Route route) {
        PoseChecker checker = new PoseChecker(new TerrainMap(place.terrain, vehicle.medium), vehicle.shape);
        int misfits = 0;
        for (int i = 1; i < route.poses.size(); ++i) {
            Route.Pose last = route.poses.get(i - 1);
            Route.Pose pose = route.poses.get(i);
            double turn = RotationMatrix.clampAngle(pose.yaw - last.yaw);
            int steps = (int) Math.ceil(Math.hypot(pose.x - last.x, pose.z - last.z) / 0.125);
            for (int step = 1; step < steps; ++step) {
                double t = (double) step / steps;
                double x = last.x + (pose.x - last.x) * t;
                double z = last.z + (pose.z - last.z) * t;
                if (!checker.canDrive(x, last.y, z, last.yaw + turn * t) && !checker.canDrive(x, pose.y, z, last.yaw + turn * t)) {
                    ++misfits;
                    break;
                }
            }
        }
        return misfits;
    }

    /**Memory this thread has allocated so far, in bytes, or -1 if this JVM can't say.**/
    private static long getAllocatedBytes() {
        try {
            java.lang.management.ThreadMXBean threads = ManagementFactory.getThreadMXBean();
            if (threads instanceof com.sun.management.ThreadMXBean) {
                return ((com.sun.management.ThreadMXBean) threads).getThreadAllocatedBytes(Thread.currentThread().getId());
            }
        } catch (Throwable unsupported) {
            //Not every JVM has it.
        }
        return -1;
    }
}
