package minecrafttransportsimulator.systems.navigation;

import minecrafttransportsimulator.entities.instances.APart;
import minecrafttransportsimulator.entities.instances.EntityVehicleF_Physics;
import minecrafttransportsimulator.entities.instances.PartGroundDevice;
import minecrafttransportsimulator.entities.instances.PartPropeller;

/**
 * How a ground vehicle turns, following MTS's own steering in AEntityVehicleD_Moving.getTurningForce().
 * <p>
 * At a steering angle of s degrees, a vehicle turns s / wheelbase * scale * groundVelocity * (speedFactor / 0.35) / 2
 * degrees a tick, while moving groundVelocity * speedFactor blocks.  The speeds cancel out, so it turns
 * s * scale / (0.7 * wheelbase) degrees for each block it drives.  The scale is 1 at low speed and drops off
 * above a ground velocity of 0.35, unless the vehicle ignores speed, so faster vehicles can't turn as tight.
 * The vehicle yaws about its origin, so that's the point that follows the curves worked out here.
 * <p>
 * It also says how high a step the vehicle climbs, in the whole blocks planning works in: see {@link #getMaxUp()}.
 * <p>
 * Speeds here are in m/s, and curvatures in radians per block, positive turning left (towards the vehicle's +X).
 *
 * @author HazedNapkin
 */
public final class VehicleKinematics {
    /**Ground velocity above which steering weakens with speed, unless the vehicle ignores speed.**/
    private static final double STEERING_FADE_VELOCITY = 0.35;
    private static final double STEERING_FADE_BASE = 0.3;
    /**
     * Most blocks a vehicle is planned to climb between neighbouring block columns.  Planning only knows how to pitch a
     * vehicle up onto a step one block high, so a vehicle that climbs more is still planned to climb one.
     */
    public static final int MAX_PLANNED_UP = 1;

    /**The distance steering divides by: the turning wheelbase, or 1 for vehicles with permanent skid steer.**/
    private final double wheelbase;
    private final double speedFactor;
    private final double steeringForceFactor;
    private final boolean steeringIgnoresSpeed;
    /**Curvature at full lock before any fade with speed, or 0 if the vehicle can't steer.**/
    private final double baseMaxCurvature;
    /**Most whole blocks it climbs between neighbouring block columns: see {@link #getMaxUp()}.**/
    private final int maxUp;

    /**A vehicle that climbs a block, as nearly every vehicle does.**/
    public VehicleKinematics(double wheelbase, double speedFactor, double steeringForceFactor, boolean steeringIgnoresSpeed) {
        this(wheelbase, speedFactor, steeringForceFactor, steeringIgnoresSpeed, MAX_PLANNED_UP);
    }

    public VehicleKinematics(double wheelbase, double speedFactor, double steeringForceFactor, boolean steeringIgnoresSpeed, int maxUp) {
        this.maxUp = Math.max(0, Math.min(MAX_PLANNED_UP, maxUp));
        this.wheelbase = wheelbase;
        this.speedFactor = speedFactor;
        this.steeringForceFactor = steeringForceFactor;
        this.steeringIgnoresSpeed = steeringIgnoresSpeed;
        this.baseMaxCurvature = wheelbase > 0 ? Math.toRadians(EntityVehicleF_Physics.MAX_RUDDER_ANGLE / (0.7 * wheelbase)) : 0;
    }

    /**
     * Takes the vehicle's steering as it is now, and its climbing.  It should be on the ground, as only grounded wheels
     * count towards its wheelbase.  It climbs a block if every set of its wheels can climb a step that high, as MTS's
     * ground devices do up to their climb height plus their own half-height (see
     * {@link minecrafttransportsimulator.baseclasses.VehicleGroundDeviceBox#getMaxStepHeight()}).
     */
    public static VehicleKinematics of(EntityVehicleF_Physics vehicle) {
        double wheelbase = vehicle.definition.motorized.hasPermanentSkidSteer ? 1 : vehicle.groundDeviceCollective.getTurningWheelbase();
        if (wheelbase == 0) {
            wheelbase = getWaterWheelbase(vehicle);
        }
        int maxUp = (int) Math.floor(vehicle.groundDeviceCollective.getMaxStepHeight());
        return new VehicleKinematics(wheelbase, vehicle.speedFactor, vehicle.steeringForceFactorVar.currentValue, vehicle.steeringForceIgnoresSpeedVar.isActive, maxUp);
    }

    /**
     * The wheelbase MTS steers a boat by on water, for one that isn't on it now, like a boat pulled up on the bank:
     * with no wheels on the ground, {@code getTurningWheelbase} spans its propellers and its ground devices, if a
     * propeller is in the water.  Out of the water none is, so it'd say the boat can't steer, though it can once it's
     * placed on the water to drive in.  0 if it has no propeller to push it on water.
     */
    private static double getWaterWheelbase(EntityVehicleF_Physics vehicle) {
        double front = 0;
        double rear = 0;
        boolean hasPropeller = false;
        for (APart part : vehicle.allParts) {
            if (part instanceof PartPropeller && part.isActiveVar.isActive && !((PartPropeller) part).definition.propeller.isRotor) {
                hasPropeller = true;
                front = Math.max(front, part.localOffset.z);
                rear = Math.min(rear, part.localOffset.z);
            } else if (part instanceof PartGroundDevice) {
                front = Math.max(front, ((PartGroundDevice) part).wheelbasePoint.z);
                rear = Math.min(rear, ((PartGroundDevice) part).wheelbasePoint.z);
            }
        }
        return hasPropeller ? front - rear : 0;
    }

    /**True if the vehicle can steer at all.**/
    public boolean canSteer() {
        return baseMaxCurvature > 0 && (!steeringIgnoresSpeed || steeringForceFactor > 0);
    }

    /**MTS's ground velocity for a speed: the motion per tick before the speed factor is applied.**/
    public double toGroundVelocity(double speed) {
        return speed / 20D / speedFactor;
    }

    /**How much steering is left at the speed, from 1 down towards 0.**/
    public double getSteeringScale(double speed) {
        if (steeringIgnoresSpeed) {
            return Math.max(0, steeringForceFactor);
        }
        double groundVelocity = toGroundVelocity(Math.abs(speed));
        return groundVelocity > STEERING_FADE_VELOCITY ? Math.pow(STEERING_FADE_BASE, groundVelocity * (1 - steeringForceFactor) - STEERING_FADE_VELOCITY) : 1;
    }

    /**The tightest curvature the vehicle can drive at the speed, at full lock.**/
    public double getMaxCurvature(double speed) {
        return baseMaxCurvature * getSteeringScale(speed);
    }

    /**The radius of the tightest circle the vehicle can drive round at the speed, or infinity if it can't steer.**/
    public double getTurnRadius(double speed) {
        double curvature = getMaxCurvature(speed);
        return curvature > 0 ? 1 / curvature : Double.POSITIVE_INFINITY;
    }

    /**
     * The fastest the vehicle can go and still drive the curvature, either way.  Returns infinity if speed doesn't
     * limit it, and 0 if it can't drive it at any speed.
     */
    public double getMaxSpeed(double curvature) {
        double needed = Math.abs(curvature);
        if (needed == 0) {
            return Double.POSITIVE_INFINITY;
        }
        if (!canSteer()) {
            return 0;
        }
        double ratio = needed / baseMaxCurvature;
        if (steeringIgnoresSpeed) {
            return ratio <= steeringForceFactor ? Double.POSITIVE_INFINITY : 0;
        }
        if (steeringForceFactor >= 1) {
            //Steering never fades.  Over 1 it even strengthens with speed, but we don't plan on needing speed to turn.
            return ratio <= 1 ? Double.POSITIVE_INFINITY : 0;
        }
        //Solve 0.3 ^ (v * (1 - factor) - 0.35) = ratio for the ground velocity v.  The scale only falls as v rises.
        double groundVelocity = (STEERING_FADE_VELOCITY + Math.log(ratio) / Math.log(STEERING_FADE_BASE)) / (1 - steeringForceFactor);
        if (groundVelocity <= STEERING_FADE_VELOCITY) {
            //Below the fade the scale is 1, so it's only drivable there if it needs no more than full lock.
            groundVelocity = ratio <= 1 ? STEERING_FADE_VELOCITY : 0;
        }
        return groundVelocity * 20D * speedFactor;
    }

    /**
     * The rudder input that drives the curvature at the speed, held to full lock.  MTS steers cars with the rudder
     * input, and a positive input steers right, so it's the opposite sign to the curvature.
     */
    public double getRudderInput(double curvature, double speed) {
        double maxCurvature = getMaxCurvature(speed);
        if (maxCurvature <= 0) {
            return 0;
        }
        double steering = EntityVehicleF_Physics.MAX_RUDDER_ANGLE * curvature / maxCurvature;
        return -Math.max(-EntityVehicleF_Physics.MAX_RUDDER_ANGLE, Math.min(EntityVehicleF_Physics.MAX_RUDDER_ANGLE, steering));
    }

    /**The curvature the vehicle drives with the rudder input at the speed.  The opposite of {@link #getRudderInput}.**/
    public double getCurvature(double rudderInput, double speed) {
        return -rudderInput / EntityVehicleF_Physics.MAX_RUDDER_ANGLE * getMaxCurvature(speed);
    }

    public double getWheelbase() {
        return wheelbase;
    }

    /**
     * Most whole blocks the vehicle climbs between neighbouring block columns: 1, or 0 for one whose wheels can't climb
     * a full block.  Steps lower than {@link TerrainMap#STEP_CLEARANCE}, like slabs, are rolled over either way.
     */
    public int getMaxUp() {
        return maxUp;
    }
}
