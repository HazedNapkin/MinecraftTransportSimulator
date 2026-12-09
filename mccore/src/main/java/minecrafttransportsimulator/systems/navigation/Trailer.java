package minecrafttransportsimulator.systems.navigation;

import minecrafttransportsimulator.baseclasses.RotationMatrix;

/**
 * Something a vehicle tows, as planning and driving need it: the space it takes up, where it's hitched, and how it
 * follows the vehicle towing it.
 * <p>
 * It follows as MTS moves a towed vehicle.  Each tick MTS turns it about its origin by the angle the hitch swept as
 * seen from there (from a point beside the origin, if the hookup is off to one side), then moves it so the hookup is
 * on the hitch.  So it pivots about its origin, wherever its wheels are, and cuts inside the towing vehicle's path on
 * turns by more the further its hookup is from its origin.  A rigid hitch, like a flatbed a vehicle's carried on,
 * turns it with the vehicle towing it instead, as one body.
 * <p>
 * Positions are as {@link VehicleShape} has them: a point x, z in a vehicle's local space is at
 * (x cos yaw + z sin yaw, -x sin yaw + z cos yaw) from its origin, with z ahead.
 *
 * @author HazedNapkin
 */
public final class Trailer {
    /**
     * Longest step the towing vehicle is moved by at a time when following it along a route, in blocks: about as far
     * as MTS moves a vehicle in a tick at the speeds routes turn at.  The trailer turns a little differently for much
     * longer steps, as it's turned towards where the hitch ends up each step.
     */
    private static final double FOLLOW_STEP = 0.25;
    /**How near the hitch may be to the point the trailer turns about for it to turn at all, in blocks, as the angle means nothing nearer.**/
    private static final double MIN_ARM = 0.05;

    /**The space it takes up, in its own local space.**/
    public final VehicleShape shape;
    /**Where it's hitched on the vehicle towing it, in that vehicle's local space.**/
    public final double hitchX;
    public final double hitchZ;
    /**Where its hookup is, in its own local space.**/
    public final double hookupX;
    public final double hookupZ;
    /**True if it's held turned with the vehicle towing it, rather than swinging behind, and the yaw it's held at from that vehicle's, in degrees.**/
    public final boolean rigid;
    public final double rigidYaw;

    public Trailer(VehicleShape shape, double hitchX, double hitchZ, double hookupX, double hookupZ, boolean rigid, double rigidYaw) {
        this.shape = shape;
        this.hitchX = hitchX;
        this.hitchZ = hitchZ;
        this.hookupX = hookupX;
        this.hookupZ = hookupZ;
        this.rigid = rigid;
        this.rigidYaw = rigid ? rigidYaw : 0;
    }

    /**
     * Where the trailer's origin is, and the yaw it faces, as {x, z, yaw}, lined up behind the vehicle towing it with
     * that vehicle's origin at x, z and facing the yaw: turned the same way, or as a rigid hitch holds it.
     */
    public double[] getLinedUp(double x, double z, double yaw) {
        double trailerYaw = yaw + rigidYaw;
        double[] hitch = toWorld(x, z, yaw, hitchX, hitchZ);
        double[] hookup = toWorld(0, 0, trailerYaw, hookupX, hookupZ);
        return new double[] { hitch[0] - hookup[0], hitch[1] - hookup[1], trailerYaw };
    }

    /**
     * The radius the towing vehicle's origin may turn at, in blocks, for the trailer to cut inside the hitch's path by
     * no more than maxCutIn blocks in a long steady turn, which is the most it does.  In a turn with the hitch going
     * round at radius R, the trailer's origin settles at radius sqrt(R^2 - L^2), L being how far the hookup is from it.
     * The hitch goes round wider than the origin, so this is a little more than needed.  0 for a rigid hitch, which
     * doesn't cut in.
     */
    public double getTurnRadius(double maxCutIn) {
        if (rigid) {
            return 0;
        }
        double length = Math.hypot(hookupX, hookupZ);
        return (length * length + maxCutIn * maxCutIn) / (2 * maxCutIn);
    }

    /**Follows the vehicle towing it from where they are now: the towing vehicle at x, z facing yaw, and the trailer at trailerX, trailerZ facing trailerYaw.**/
    public Follower follow(double x, double z, double yaw, double trailerX, double trailerZ, double trailerYaw) {
        return new Follower(x, z, yaw, trailerX, trailerZ, trailerYaw);
    }

    /**Follows the vehicle towing it from the trailer lined up behind it, with the towing vehicle at x, z facing yaw.**/
    public Follower follow(double x, double z, double yaw) {
        double[] linedUp = getLinedUp(x, z, yaw);
        return new Follower(x, z, yaw, linedUp[0], linedUp[1], linedUp[2]);
    }

    /**
     * Follows the trailer along the route, lined up behind the towing vehicle at its start, as it's towed along it, and
     * returns the index of the first pose where it doesn't fit, or -1 if it fits all the way.  At each pose it must be
     * on ground within maxUp and maxDown blocks of the pose's, fit there as the checker says it can drive, which the
     * checker must be for the trailer's shape, and be turned no more than maxHitchAngle degrees from the towing vehicle.
     * The towing vehicle is moved along in steps of {@link #FOLLOW_STEP}, so this does a few times as much work as
     * there are poses.  It allocates only the follower.
     */
    public int findMisfit(Route route, PoseChecker checker, int maxUp, int maxDown, double maxHitchAngle) {
        Route.Pose start = route.getStart();
        Follower follower = follow(start.x, start.z, start.yaw);
        double height = shape.top - shape.bottom;
        for (int i = 0; i < route.poses.size(); ++i) {
            Route.Pose pose = route.poses.get(i);
            if (i > 0) {
                Route.Pose last = route.poses.get(i - 1);
                double turn = RotationMatrix.clampAngle(pose.yaw - last.yaw);
                int steps = Math.max(1, (int) Math.ceil(Math.hypot(pose.x - last.x, pose.z - last.z) / FOLLOW_STEP));
                for (int step = 1; step <= steps; ++step) {
                    double t = (double) step / steps;
                    follower.step(last.x + (pose.x - last.x) * t, last.z + (pose.z - last.z) * t, last.yaw + turn * t);
                }
            }
            if (Math.abs(RotationMatrix.clampAngle(follower.yaw - pose.yaw - rigidYaw)) > maxHitchAngle) {
                return i;
            }
            int y = checker.terrain.findSurface((int) Math.floor(follower.x), (int) Math.floor(follower.z), pose.y, maxUp, maxDown, height);
            if (y == TerrainMap.NO_SURFACE || !checker.canDrive(follower.x, y, follower.z, follower.yaw)) {
                return i;
            }
        }
        return -1;
    }

    /**The point in a vehicle's local space at lx, lz, in the world, with the vehicle's origin at x, z facing yaw, as {x, z}.**/
    private static double[] toWorld(double x, double z, double yaw, double lx, double lz) {
        double sin = Math.sin(Math.toRadians(yaw));
        double cos = Math.cos(Math.toRadians(yaw));
        return new double[] { x + lx * cos + lz * sin, z - lx * sin + lz * cos };
    }

    /**
     * The trailer being towed, moved as MTS moves it each time the vehicle towing it moves: see {@link Trailer}.  Its
     * origin and yaw are where it is now.
     */
    public final class Follower {
        public double x;
        public double z;
        public double yaw;
        /**Where the hitch was the last step.**/
        private double lastHitchX;
        private double lastHitchZ;

        private Follower(double towX, double towZ, double towYaw, double x, double z, double yaw) {
            this.x = x;
            this.z = z;
            this.yaw = yaw;
            double sin = Math.sin(Math.toRadians(towYaw));
            double cos = Math.cos(Math.toRadians(towYaw));
            lastHitchX = towX + hitchX * cos + hitchZ * sin;
            lastHitchZ = towZ - hitchX * sin + hitchZ * cos;
        }

        /**Moves the trailer after the vehicle towing it, which is now at x, z facing yaw.**/
        public void step(double towX, double towZ, double towYaw) {
            double sin = Math.sin(Math.toRadians(towYaw));
            double cos = Math.cos(Math.toRadians(towYaw));
            double hitchWorldX = towX + hitchX * cos + hitchZ * sin;
            double hitchWorldZ = towZ - hitchX * sin + hitchZ * cos;
            if (rigid) {
                yaw = towYaw + rigidYaw;
            } else {
                //Turn about the point beside the origin level with the hookup by the angle the hitch swept round it.
                double trailerSin = Math.sin(Math.toRadians(yaw));
                double trailerCos = Math.cos(Math.toRadians(yaw));
                double pivotX = x + hookupX * trailerCos;
                double pivotZ = z - hookupX * trailerSin;
                double lastDX = lastHitchX - pivotX;
                double lastDZ = lastHitchZ - pivotZ;
                double nowDX = hitchWorldX - pivotX;
                double nowDZ = hitchWorldZ - pivotZ;
                if (Math.hypot(lastDX, lastDZ) > MIN_ARM && Math.hypot(nowDX, nowDZ) > MIN_ARM) {
                    yaw += RotationMatrix.clampAngle(Math.toDegrees(Math.atan2(nowDX, nowDZ) - Math.atan2(lastDX, lastDZ)));
                }
            }
            //Then move it so its hookup is on the hitch.
            double trailerSin = Math.sin(Math.toRadians(yaw));
            double trailerCos = Math.cos(Math.toRadians(yaw));
            x = hitchWorldX - (hookupX * trailerCos + hookupZ * trailerSin);
            z = hitchWorldZ - (-hookupX * trailerSin + hookupZ * trailerCos);
            lastHitchX = hitchWorldX;
            lastHitchZ = hitchWorldZ;
        }
    }
}
