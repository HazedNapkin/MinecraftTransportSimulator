package minecrafttransportsimulator.systems.navigation;

import minecrafttransportsimulator.baseclasses.Point3D;
import minecrafttransportsimulator.baseclasses.RotationMatrix;
import minecrafttransportsimulator.entities.instances.EntityVehicleF_Physics;

/**
 * Flies an aircraft to a point, ignoring its normal flight physics: anything that needs an aircraft to fly itself
 * somewhere, like a vehicle summoned by phone, sets a target and it's flown there.
 * <p>
 * The target is set on the server in variables on the vehicle, which are saved with it and synced to clients.  This
 * runs on both sides every tick, just before the vehicle is moved, so clients fly the same path instead of fighting
 * server corrections.  It overrides the vehicle's motion and rotation for the tick, so collisions still apply.
 *
 * @author HazedNapkin
 */
public final class FlightAutopilot {
    private static final String VAR_ACTIVE = "autopilot_fly";
    private static final String VAR_X = "autopilot_fly_x";
    private static final String VAR_Y = "autopilot_fly_y";
    private static final String VAR_Z = "autopilot_fly_z";
    /**Top speed, in blocks per tick.**/
    private static final String VAR_SPEED = "autopilot_fly_speed";
    /**If set, the heading to turn to, even while moving sideways.**/
    private static final String VAR_TURN = "autopilot_fly_turn";
    private static final String VAR_YAW = "autopilot_fly_yaw";

    /**Fraction of the remaining distance covered each tick, so we ease into the target.**/
    private static final double APPROACH_RATE = 0.08;
    /**Fraction of any pitch or roll levelled out each tick.**/
    private static final double LEVEL_RATE = 0.15;
    /**Fastest the aircraft turns to face where it's going, in degrees per tick.**/
    private static final double MAX_YAW_RATE = 3;
    /**How near a heading an aircraft must face to count as facing it, in degrees.**/
    private static final double FACING_TOLERANCE = 1.5;

    private FlightAutopilot() {
    }

    /**Flies the vehicle a tick towards its target, if it has one.  Both sides, just before the vehicle is moved.**/
    public static void apply(EntityVehicleF_Physics vehicle) {
        if (!vehicle.getOrCreateVariable(VAR_ACTIVE).isActive) {
            return;
        }
        Point3D toTarget = getTarget(vehicle).subtract(vehicle.position);
        double distance = toTarget.length();
        double speed = Math.min(vehicle.getOrCreateVariable(VAR_SPEED).currentValue, distance * APPROACH_RATE);
        Point3D velocity = distance > 0.01 ? toTarget.scale(speed / distance) : new Point3D();
        vehicle.motion.set(velocity).scale(1D / vehicle.speedFactor);

        //Turn to the set heading, if there is one, whichever way we're moving.  Otherwise face where
        //we're going while moving sideways, and hold heading when climbing or descending.
        double yawDelta = 0;
        if (vehicle.getOrCreateVariable(VAR_TURN).isActive) {
            yawDelta = RotationMatrix.clampAngle(vehicle.getOrCreateVariable(VAR_YAW).currentValue - vehicle.orientation.angles.y) * 0.1;
        } else if (Math.hypot(velocity.x, velocity.z) > 0.15) {
            double desiredYaw = Math.toDegrees(Math.atan2(velocity.x, velocity.z));
            yawDelta = RotationMatrix.clampAngle(desiredYaw - vehicle.orientation.angles.y) * 0.1;
        }
        yawDelta = Math.max(-MAX_YAW_RATE, Math.min(MAX_YAW_RATE, yawDelta));
        vehicle.rotation.angles.set(-vehicle.orientation.angles.x * LEVEL_RATE, yawDelta, -vehicle.orientation.angles.z * LEVEL_RATE);
    }

    /**Where the vehicle is being flown to.**/
    public static Point3D getTarget(EntityVehicleF_Physics vehicle) {
        return new Point3D(vehicle.getOrCreateVariable(VAR_X).currentValue, vehicle.getOrCreateVariable(VAR_Y).currentValue, vehicle.getOrCreateVariable(VAR_Z).currentValue);
    }

    /**True while the vehicle is being flown.**/
    public static boolean isActive(EntityVehicleF_Physics vehicle) {
        return vehicle.getOrCreateVariable(VAR_ACTIVE).isActive;
    }

    /**Server only: points the aircraft at a new target, to fly to at up to the speed in blocks a tick.**/
    public static void flyTo(EntityVehicleF_Physics vehicle, Point3D target, double speed) {
        vehicle.getOrCreateVariable(VAR_X).setTo(target.x, true);
        vehicle.getOrCreateVariable(VAR_Y).setTo(target.y, true);
        vehicle.getOrCreateVariable(VAR_Z).setTo(target.z, true);
        vehicle.getOrCreateVariable(VAR_SPEED).setTo(speed, true);
        vehicle.getOrCreateVariable(VAR_ACTIVE).setTo(1, true);
    }

    /**Server only: turns the aircraft smoothly to face the yaw, whichever way it's moving, until it stops.**/
    public static void turnTo(EntityVehicleF_Physics vehicle, double yaw) {
        vehicle.getOrCreateVariable(VAR_YAW).setTo(yaw, true);
        vehicle.getOrCreateVariable(VAR_TURN).setTo(1, true);
    }

    /**True if an aircraft facing currentYaw is within {@link #FACING_TOLERANCE} of the yaw.**/
    public static boolean isFacing(double currentYaw, double yaw) {
        return Math.abs(RotationMatrix.clampAngle(yaw - currentYaw)) < FACING_TOLERANCE;
    }

    /**Server only: hands the aircraft back to its normal physics.**/
    public static void stop(EntityVehicleF_Physics vehicle) {
        vehicle.getOrCreateVariable(VAR_ACTIVE).setTo(0, true);
        vehicle.getOrCreateVariable(VAR_TURN).setTo(0, true);
    }
}
