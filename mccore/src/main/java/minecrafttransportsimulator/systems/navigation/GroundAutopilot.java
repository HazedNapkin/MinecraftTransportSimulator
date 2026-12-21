package minecrafttransportsimulator.systems.navigation;

import java.util.Map;
import java.util.UUID;
import java.util.concurrent.ConcurrentHashMap;

import minecrafttransportsimulator.baseclasses.Point3D;
import minecrafttransportsimulator.baseclasses.RotationMatrix;
import minecrafttransportsimulator.entities.instances.EntityVehicleF_Physics;
import minecrafttransportsimulator.mcinterface.InterfaceManager;
import minecrafttransportsimulator.packets.instances.PacketVehicleGroundAutopilot;

/**
 * Drives a ground vehicle kinematically on both client and server, bypassing its normal throttle, brake and steering
 * physics while leaving gravity and world collisions intact.
 * <p>
 * Supports two modes:
 * <ul>
 *   <li><b>Terminal skid ({@link #MODE_SKID}):</b> synced entirely via vehicle variables, used for the final
 *       powerslide / skid-to-stop stretch after a real-physics approach.  Decouples velocity from heading for a
 *       tail-out slip angle, counter-steers the front wheels, adds braking nose-dive and outward body roll, and
 *       activates MTS's {@code ground_slipping} / {@code ground_skidding} effects.</li>
 *   <li><b>Full scripted route ({@link #MODE_SCRIPTED}):</b> synced via {@link PacketVehicleGroundAutopilot}, follows
 *       a planned {@link Route} and {@link SpeedProfile} along its entire length with dynamic corner drifting,
 *       synthetic throttle/brake cues, pause-on-obstacle support, and a seamless transition into the terminal skid
 *       near the goal.</li>
 * </ul>
 * Both sides run {@link #apply(EntityVehicleF_Physics)} every tick just before {@code moveVehicle()}, keeping client
 * and server motion in lockstep without rubber-banding.
 *
 * @author HazedNapkin
 */
public final class GroundAutopilot {
    public static final int MODE_OFF = 0;
    public static final int MODE_SKID = 1;
    public static final int MODE_SCRIPTED = 2;

    /**Synced mode variable: 0 = off, 1 = terminal skid, 2 = full scripted route.**/
    private static final String VAR_MODE = "autopilot_ground_mode";
    /**Synced pause flag for Mode 2 when giving way to an obstacle.**/
    private static final String VAR_PAUSED = "autopilot_ground_paused";
    /**Synced skid state variables (used by Mode 1).**/
    private static final String VAR_SKID_TX = "autopilot_skid_tx";
    private static final String VAR_SKID_TZ = "autopilot_skid_tz";
    private static final String VAR_SKID_TYAW = "autopilot_skid_tyaw";
    private static final String VAR_SKID_SX = "autopilot_skid_sx";
    private static final String VAR_SKID_SZ = "autopilot_skid_sz";
    private static final String VAR_SKID_SYAW = "autopilot_skid_syaw";
    private static final String VAR_SKID_SPEED = "autopilot_skid_speed";
    private static final String VAR_SKID_DIR = "autopilot_skid_dir";
    private static final String VAR_SKID_ANGLE = "autopilot_skid_angle";
    private static final String VAR_SKID_DURATION = "autopilot_skid_duration";
    private static final String VAR_SKID_TICK = "autopilot_skid_tick";
    private static final String VAR_SKID_ROLL = "autopilot_skid_roll";
    private static final String VAR_SKID_PITCH = "autopilot_skid_pitch";

    /**Default skid tuning parameters.**/
    public static final double DEFAULT_SKID_ANGLE = 65;
    public static final double DEFAULT_SKID_BRAKING = 10;
    public static final double DEFAULT_SKID_ROLL = 6;
    public static final double DEFAULT_SKID_PITCH = 4;
    public static final double MAX_SKID_ANGLE = 110;
    private static final double MIN_SKID_TICKS = 12;
    private static final double MAX_SKID_TICKS = 55;
    /**Maximum yaw change per tick in degrees, to keep rotation smooth.**/
    private static final double MAX_YAW_STEP = 20;
    /**How fast pitch and roll chase their targets each tick.**/
    private static final double TILT_RATE = 0.35;
    /**Acceleration rate when resuming from pause or speeding up in scripted route mode, in m/s^2.**/
    private static final double SCRIPTED_ACCEL = 8.0;
    /**Lateral acceleration threshold above which corner drifting kicks in during scripted mode, in m/s^2.**/
    private static final double CORNER_DRIFT_THRESHOLD = 3.5;

    /**Active scripted route states per vehicle UUID (separate maps by side to avoid client/server collision in singleplayer).**/
    private static final Map<UUID, ScriptedState> serverRoutes = new ConcurrentHashMap<>();
    private static final Map<UUID, ScriptedState> clientRoutes = new ConcurrentHashMap<>();
    /**Active skidding flag per vehicle UUID & side so PartGroundDevice can trigger ground_skidding safely.**/
    private static final Map<UUID, Boolean> serverSkidding = new ConcurrentHashMap<>();
    private static final Map<UUID, Boolean> clientSkidding = new ConcurrentHashMap<>();

    private GroundAutopilot() {
    }

    /**Immutable scripted route payload synced to clients via {@link PacketVehicleGroundAutopilot}.**/
    public static final class ScriptedRoute {
        public final float[] x;
        public final float[] y;
        public final float[] z;
        public final float[] yaw;
        public final float[] curvature;
        public final float[] speed;
        public final double[] distances;
        public final float skidDir;
        public final float skidAngle;
        public final float skidBraking;
        public final float skidDistance;
        public final float skidRoll;
        public final float skidPitch;
        public final float goalYaw;

        public ScriptedRoute(float[] x, float[] y, float[] z, float[] yaw, float[] curvature, float[] speed, float skidDir, float skidAngle, float skidBraking, float skidDistance, float skidRoll, float skidPitch, float goalYaw) {
            this.x = x;
            this.y = y;
            this.z = z;
            this.yaw = yaw;
            this.curvature = curvature;
            this.speed = speed;
            this.distances = new double[x.length];
            for (int i = 1; i < x.length; ++i) {
                this.distances[i] = this.distances[i - 1] + Math.hypot(x[i] - x[i - 1], z[i] - z[i - 1]);
            }
            this.skidDir = skidDir;
            this.skidAngle = skidAngle;
            this.skidBraking = skidBraking;
            this.skidDistance = skidDistance;
            this.skidRoll = skidRoll;
            this.skidPitch = skidPitch;
            this.goalYaw = goalYaw;
        }

        public double totalLength() {
            return distances.length > 0 ? distances[distances.length - 1] : 0;
        }

        /**Builds a compact scripted route from a planned {@link Route} and {@link SpeedProfile}.**/
        public static ScriptedRoute from(Route route, SpeedProfile profile, double skidDir, double skidAngle, double skidBraking, double skidDistance, double skidRoll, double skidPitch) {
            int n = route.poses.size();
            float[] x = new float[n];
            float[] y = new float[n];
            float[] z = new float[n];
            float[] yaw = new float[n];
            float[] curvature = new float[n];
            float[] speed = new float[n];
            for (int i = 0; i < n; ++i) {
                Route.Pose pose = route.poses.get(i);
                x[i] = (float) pose.x;
                y[i] = (float) pose.y;
                z[i] = (float) pose.z;
                yaw[i] = (float) pose.yaw;
                curvature[i] = (float) pose.curvature;
                speed[i] = (float) profile.speeds[i];
            }
            return new ScriptedRoute(x, y, z, yaw, curvature, speed, (float) skidDir, (float) skidAngle, (float) skidBraking, (float) skidDistance, (float) skidRoll, (float) skidPitch, (float) route.goal.yaw);
        }
    }

    /**Per-vehicle runtime progress for Mode 2 (full scripted route).**/
    public static final class ScriptedState {
        public final ScriptedRoute route;
        public double along;
        public double currentSpeed;
        public boolean inTerminalSkid;
        public double skidStartX;
        public double skidStartZ;
        public double skidStartYaw;
        public double skidEntrySpeed;
        public double skidDuration;
        public double skidTick;
        public boolean finished;

        ScriptedState(ScriptedRoute route, double startAlong, double startSpeed) {
            this.route = route;
            this.along = startAlong;
            this.currentSpeed = startSpeed;
        }
    }

    /**True if either ground autopilot mode is active on the vehicle.**/
    public static boolean isActive(EntityVehicleF_Physics vehicle) {
        return getMode(vehicle) != MODE_OFF;
    }

    /**The active ground autopilot mode: {@link #MODE_OFF}, {@link #MODE_SKID}, or {@link #MODE_SCRIPTED}.**/
    public static int getMode(EntityVehicleF_Physics vehicle) {
        return (int) Math.round(vehicle.getOrCreateVariable(VAR_MODE).currentValue);
    }

    /**True while the vehicle is actively skidding/drifting under ground autopilot, for wheel effects without flat-tire wear.**/
    public static boolean isSkidding(EntityVehicleF_Physics vehicle) {
        if (vehicle == null) {
            return false;
        }
        Map<UUID, Boolean> map = vehicle.world.isClient() ? clientSkidding : serverSkidding;
        return Boolean.TRUE.equals(map.get(vehicle.uniqueUUID));
    }

    /**True once the active skid or scripted route has reached the goal and stopped.**/
    public static boolean isFinished(EntityVehicleF_Physics vehicle) {
        int mode = getMode(vehicle);
        if (mode == MODE_SKID) {
            double duration = vehicle.getOrCreateVariable(VAR_SKID_DURATION).currentValue;
            double tick = vehicle.getOrCreateVariable(VAR_SKID_TICK).currentValue;
            return duration <= 0 || tick >= duration;
        }
        if (mode == MODE_SCRIPTED) {
            ScriptedState state = getRouteMap(vehicle).get(vehicle.uniqueUUID);
            return state == null || state.finished;
        }
        return true;
    }

    /**
     * True while the vehicle is skidding to its stop: the whole of {@link #MODE_SKID}, and the end of a scripted route.
     * A skid can't pause, as {@link #setPaused} doesn't stop one, so what drives it must cut it short instead.
     */
    public static boolean isInTerminalSkid(EntityVehicleF_Physics vehicle) {
        int mode = getMode(vehicle);
        if (mode == MODE_SKID) {
            return true;
        }
        if (mode == MODE_SCRIPTED) {
            ScriptedState state = getRouteMap(vehicle).get(vehicle.uniqueUUID);
            return state != null && state.inTerminalSkid;
        }
        return false;
    }

    /**Returns how far along the scripted route the vehicle currently is, in blocks (or 0 if not in scripted mode).**/
    public static double getScriptedAlong(EntityVehicleF_Physics vehicle) {
        ScriptedState state = getRouteMap(vehicle).get(vehicle.uniqueUUID);
        return state != null ? state.along : 0;
    }

    /**Returns the current speed of the scripted route controller, in m/s (or 0 if not in scripted mode).**/
    public static double getScriptedSpeed(EntityVehicleF_Physics vehicle) {
        ScriptedState state = getRouteMap(vehicle).get(vehicle.uniqueUUID);
        return state != null ? state.currentSpeed : 0;
    }

    /**Server only: starts a Mode 1 terminal skid-to-stop from the vehicle's current pose to the target pose.**/
    public static void startSkid(EntityVehicleF_Physics vehicle, double targetX, double targetZ, double targetYaw, double entrySpeed, double skidDir, double skidAngle, double skidBraking, double skidRoll, double skidPitch) {
        double sx = vehicle.position.x;
        double sz = vehicle.position.z;
        double syaw = vehicle.orientation.angles.y;
        double dist = Math.hypot(targetX - sx, targetZ - sz);
        double speed = Math.max(3.0, entrySpeed);
        double braking = Math.max(3.0, skidBraking);
        //Duration from kinematics: t = 2 * dist / speed (or speed / braking), clamped to look punchy.
        double durationSeconds = dist > 0.5 ? Math.max(speed / braking, 2.0 * dist / Math.max(speed, 4.0)) : 0.6;
        double durationTicks = Math.max(MIN_SKID_TICKS, Math.min(MAX_SKID_TICKS, Math.round(durationSeconds * 20.0)));
        double clampedAngle = Math.max(0, Math.min(MAX_SKID_ANGLE, skidAngle));

        vehicle.getOrCreateVariable(VAR_SKID_TX).setTo(targetX, true);
        vehicle.getOrCreateVariable(VAR_SKID_TZ).setTo(targetZ, true);
        vehicle.getOrCreateVariable(VAR_SKID_TYAW).setTo(targetYaw, true);
        vehicle.getOrCreateVariable(VAR_SKID_SX).setTo(sx, true);
        vehicle.getOrCreateVariable(VAR_SKID_SZ).setTo(sz, true);
        vehicle.getOrCreateVariable(VAR_SKID_SYAW).setTo(syaw, true);
        vehicle.getOrCreateVariable(VAR_SKID_SPEED).setTo(speed, true);
        vehicle.getOrCreateVariable(VAR_SKID_DIR).setTo(skidDir, true);
        vehicle.getOrCreateVariable(VAR_SKID_ANGLE).setTo(clampedAngle, true);
        vehicle.getOrCreateVariable(VAR_SKID_DURATION).setTo(durationTicks, true);
        vehicle.getOrCreateVariable(VAR_SKID_TICK).setTo(0, true);
        vehicle.getOrCreateVariable(VAR_SKID_ROLL).setTo(skidRoll, true);
        vehicle.getOrCreateVariable(VAR_SKID_PITCH).setTo(skidPitch, true);
        vehicle.getOrCreateVariable(VAR_PAUSED).setTo(0, true);
        vehicle.getOrCreateVariable(VAR_MODE).setTo(MODE_SKID, true);
    }

    /**Server only: starts Mode 2 full scripted route following and syncs the route to tracking clients.**/
    public static void startScriptedRoute(EntityVehicleF_Physics vehicle, ScriptedRoute route, double startAlong, double startSpeed) {
        ScriptedState state = new ScriptedState(route, startAlong, startSpeed);
        serverRoutes.put(vehicle.uniqueUUID, state);
        vehicle.getOrCreateVariable(VAR_PAUSED).setTo(0, true);
        vehicle.getOrCreateVariable(VAR_MODE).setTo(MODE_SCRIPTED, true);
        syncScriptedRoute(vehicle);
    }

    /**Server only: re-sends the active scripted route with current progress so late-tracking clients stay in lockstep.**/
    public static void syncScriptedRoute(EntityVehicleF_Physics vehicle) {
        ScriptedState state = serverRoutes.get(vehicle.uniqueUUID);
        if (state != null) {
            InterfaceManager.packetInterface.sendToAllClients(new PacketVehicleGroundAutopilot(vehicle, state.route, (float) state.along, (float) state.currentSpeed));
        }
    }

    /**Server only: pauses or resumes Mode 2 scripted route movement (e.g. while giving way to an obstacle).**/
    public static void setPaused(EntityVehicleF_Physics vehicle, boolean paused) {
        double value = paused ? 1 : 0;
        if (vehicle.getOrCreateVariable(VAR_PAUSED).currentValue != value) {
            vehicle.getOrCreateVariable(VAR_PAUSED).setTo(value, true);
        }
    }

    /**Client packet handler: installs or clears a scripted route on the client.**/
    public static void applyClientRoute(EntityVehicleF_Physics vehicle, ScriptedRoute route, float along, float speed) {
        if (route == null || route.x.length < 2) {
            clientRoutes.remove(vehicle.uniqueUUID);
            clientSkidding.remove(vehicle.uniqueUUID);
        } else {
            clientRoutes.put(vehicle.uniqueUUID, new ScriptedState(route, along, speed));
        }
    }

    /**Server only: stops ground autopilot, restores clean vehicle state, and notifies clients.**/
    public static void stop(EntityVehicleF_Physics vehicle) {
        int prevMode = getMode(vehicle);
        serverRoutes.remove(vehicle.uniqueUUID);
        serverSkidding.remove(vehicle.uniqueUUID);
        if (prevMode != MODE_OFF) {
            vehicle.getOrCreateVariable(VAR_MODE).setTo(MODE_OFF, true);
            vehicle.getOrCreateVariable(VAR_PAUSED).setTo(0, true);
            vehicle.slipping = false;
            if (prevMode == MODE_SCRIPTED && !vehicle.world.isClient()) {
                InterfaceManager.packetInterface.sendToAllClients(new PacketVehicleGroundAutopilot(vehicle, null, 0, 0));
            }
        }
    }

    /**
     * Forgets what this side keeps of the vehicle, when it's removed or unloaded, so a route it was driving isn't kept
     * for ever.  Only this side's: in single player the other side's copy of the vehicle is still there.  If it was
     * driving, it's saved in the mode it was in, and whatever drove it parks it when it's loaded again.
     */
    public static void forget(EntityVehicleF_Physics vehicle) {
        getRouteMap(vehicle).remove(vehicle.uniqueUUID);
        (vehicle.world.isClient() ? clientSkidding : serverSkidding).remove(vehicle.uniqueUUID);
    }

    /**Runs one tick of ground autopilot on both client and server, just before {@code moveVehicle()}.**/
    public static void apply(EntityVehicleF_Physics vehicle) {
        int mode = getMode(vehicle);
        if (mode == MODE_OFF) {
            setSkidding(vehicle, false);
            return;
        }
        if (mode == MODE_SKID) {
            applyTerminalSkid(vehicle);
        } else if (mode == MODE_SCRIPTED) {
            applyScriptedRoute(vehicle);
        }
    }

    /**Executes one tick of Mode 1 (Option A terminal skid).**/
    private static void applyTerminalSkid(EntityVehicleF_Physics vehicle) {
        double tx = vehicle.getOrCreateVariable(VAR_SKID_TX).currentValue;
        double tz = vehicle.getOrCreateVariable(VAR_SKID_TZ).currentValue;
        double tyaw = vehicle.getOrCreateVariable(VAR_SKID_TYAW).currentValue;
        double sx = vehicle.getOrCreateVariable(VAR_SKID_SX).currentValue;
        double sz = vehicle.getOrCreateVariable(VAR_SKID_SZ).currentValue;
        double syaw = vehicle.getOrCreateVariable(VAR_SKID_SYAW).currentValue;
        double entrySpeed = vehicle.getOrCreateVariable(VAR_SKID_SPEED).currentValue;
        double dir = vehicle.getOrCreateVariable(VAR_SKID_DIR).currentValue;
        double peakAngle = vehicle.getOrCreateVariable(VAR_SKID_ANGLE).currentValue;
        double duration = Math.max(1, vehicle.getOrCreateVariable(VAR_SKID_DURATION).currentValue);
        double tick = vehicle.getOrCreateVariable(VAR_SKID_TICK).currentValue + 1;
        double maxRoll = vehicle.getOrCreateVariable(VAR_SKID_ROLL).currentValue;
        double maxPitch = vehicle.getOrCreateVariable(VAR_SKID_PITCH).currentValue;

        vehicle.getOrCreateVariable(VAR_SKID_TICK).setTo(tick, false);
        stepSkidPose(vehicle, sx, sz, syaw, tx, tz, tyaw, entrySpeed, dir, peakAngle, maxRoll, maxPitch, tick, duration);
    }

    /**Executes one tick of Mode 2 (Option B full scripted route).**/
    private static void applyScriptedRoute(EntityVehicleF_Physics vehicle) {
        ScriptedState state = getRouteMap(vehicle).get(vehicle.uniqueUUID);
        if (state == null || state.route.x.length < 2) {
            //Wait for route packet on client without fighting server.
            setSkidding(vehicle, false);
            return;
        }
        ScriptedRoute route = state.route;
        double totalLength = route.totalLength();
        boolean paused = vehicle.getOrCreateVariable(VAR_PAUSED).isActive;

        if (state.finished) {
            vehicle.motion.x = 0;
            vehicle.motion.z = 0;
            vehicle.rotation.angles.set(-vehicle.orientation.angles.x * TILT_RATE, 0, -vehicle.orientation.angles.z * TILT_RATE);
            vehicle.slipping = false;
            setSkidding(vehicle, false);
            return;
        }

        if (paused && !state.inTerminalSkid) {
            state.currentSpeed = Math.max(0, state.currentSpeed - Math.max(4.0, route.skidBraking) * DriveControls.TICK);
            if (state.currentSpeed < 0.1) {
                state.currentSpeed = 0;
                vehicle.motion.x = 0;
                vehicle.motion.z = 0;
                vehicle.rotation.angles.set(-vehicle.orientation.angles.x * TILT_RATE, 0, -vehicle.orientation.angles.z * TILT_RATE);
                vehicle.brakeVar.setTo(1, false);
                vehicle.throttleVar.setTo(0, false);
                vehicle.slipping = false;
                setSkidding(vehicle, false);
                return;
            }
        }

        double remaining = totalLength - state.along;
        if (!state.inTerminalSkid && !paused && remaining <= route.skidDistance && state.currentSpeed >= 3.0) {
            //Enter terminal skid seamlessly from current pose.
            state.inTerminalSkid = true;
            state.skidStartX = vehicle.position.x;
            state.skidStartZ = vehicle.position.z;
            state.skidStartYaw = vehicle.orientation.angles.y;
            state.skidEntrySpeed = Math.max(3.0, state.currentSpeed);
            int last = route.x.length - 1;
            double dist = Math.hypot(route.x[last] - state.skidStartX, route.z[last] - state.skidStartZ);
            double braking = Math.max(3.0, route.skidBraking);
            double durationSeconds = dist > 0.5 ? Math.max(state.skidEntrySpeed / braking, 2.0 * dist / Math.max(state.skidEntrySpeed, 4.0)) : 0.6;
            state.skidDuration = Math.max(MIN_SKID_TICKS, Math.min(MAX_SKID_TICKS, Math.round(durationSeconds * 20.0)));
            state.skidTick = 0;
        }

        if (state.inTerminalSkid) {
            state.skidTick += 1;
            int last = route.x.length - 1;
            stepSkidPose(vehicle, state.skidStartX, state.skidStartZ, state.skidStartYaw, route.x[last], route.z[last], route.goalYaw, state.skidEntrySpeed, route.skidDir, route.skidAngle, route.skidRoll, route.skidPitch, state.skidTick, state.skidDuration);
            state.along = Math.min(totalLength, totalLength - (1.0 - Math.min(1.0, state.skidTick / state.skidDuration)) * route.skidDistance);
            state.currentSpeed = state.skidEntrySpeed * Math.max(0, 1.0 - state.skidTick / state.skidDuration);
            if (state.skidTick >= state.skidDuration) {
                state.finished = true;
            }
            return;
        }

        //Advance along the route poses.
        Sample sample = sampleRoute(route, state.along);
        double targetSpeed = paused ? 0 : Math.max(1.5, sample.speed);
        if (state.currentSpeed < targetSpeed) {
            state.currentSpeed = Math.min(targetSpeed, state.currentSpeed + SCRIPTED_ACCEL * DriveControls.TICK);
        } else if (state.currentSpeed > targetSpeed) {
            state.currentSpeed = Math.max(targetSpeed, state.currentSpeed - Math.max(4.0, route.skidBraking) * DriveControls.TICK);
        }
        state.along = Math.min(totalLength, state.along + state.currentSpeed * DriveControls.TICK);
        if (state.along >= totalLength - 0.15) {
            state.finished = true;
            vehicle.motion.x = 0;
            vehicle.motion.z = 0;
            vehicle.rotation.angles.set(-vehicle.orientation.angles.x * TILT_RATE, 0, -vehicle.orientation.angles.z * TILT_RATE);
            vehicle.slipping = false;
            setSkidding(vehicle, false);
            return;
        }

        Sample next = sampleRoute(route, state.along);
        double vx = next.x - vehicle.position.x;
        double vz = next.z - vehicle.position.z;
        double maxStep = Math.max(state.currentSpeed * DriveControls.TICK * 1.5, 0.8);
        double stepDist = Math.hypot(vx, vz);
        if (stepDist > maxStep && stepDist > 1e-6) {
            vx *= maxStep / stepDist;
            vz *= maxStep / stepDist;
        }
        vehicle.motion.x = vx / vehicle.speedFactor;
        vehicle.motion.z = vz / vehicle.speedFactor;

        //Dynamic corner drifting: kick the tail out proportionally to lateral acceleration on fast turns.
        double latAccel = next.curvature * state.currentSpeed * state.currentSpeed;
        double driftSlip = 0;
        if (Math.abs(latAccel) > CORNER_DRIFT_THRESHOLD && route.skidAngle > 0) {
            double excess = Math.signum(latAccel) * (Math.abs(latAccel) - CORNER_DRIFT_THRESHOLD);
            driftSlip = Math.max(-32, Math.min(32, excess * 3.0));
        }
        double desiredYaw = RotationMatrix.clampAngle(next.yaw + driftSlip);
        double yawDelta = Math.max(-MAX_YAW_STEP, Math.min(MAX_YAW_STEP, RotationMatrix.clampAngle(desiredYaw - vehicle.orientation.angles.y)));

        //Weight transfer: lean outward in corners, pitch slightly back on accel / forward on braking.
        double targetRoll = Math.max(-route.skidRoll, Math.min(route.skidRoll, -latAccel * 0.55));
        boolean braking = state.currentSpeed > targetSpeed + 0.5 || paused;
        double targetPitch = braking ? route.skidPitch * 0.6 : (state.currentSpeed < targetSpeed - 0.5 ? -route.skidPitch * 0.35 : 0);
        double pitchDelta = (targetPitch - vehicle.orientation.angles.x) * TILT_RATE;
        double rollDelta = (targetRoll - vehicle.orientation.angles.z) * TILT_RATE;
        vehicle.rotation.angles.set(pitchDelta, yawDelta, rollDelta);

        //Front wheels steer into corners, or counter-steer during a drift.
        double wheelAngle = Math.abs(driftSlip) > 6 ? -driftSlip * 0.85 : Math.max(-35, Math.min(35, -Math.toDegrees(next.curvature) * 1.5));
        vehicle.rudderAngleVar.setTo(wheelAngle, false);
        vehicle.throttleVar.setTo(braking ? 0 : 0.75, false);
        vehicle.brakeVar.setTo(braking ? 1 : 0, false);

        boolean drifting = Math.abs(driftSlip) > 8;
        vehicle.slipping = drifting;
        setSkidding(vehicle, drifting);
    }

    /**Shared kinematic terminal skid math used by both Mode 1 (Option A) and Mode 2 (Option B).**/
    private static void stepSkidPose(EntityVehicleF_Physics vehicle, double sx, double sz, double syaw, double tx, double tz, double tyaw, double entrySpeed, double dir, double peakAngle, double maxRoll, double maxPitch, double tick, double duration) {
        double u = Math.max(0, Math.min(1, tick / duration));
        if (u >= 1.0) {
            vehicle.motion.x = 0;
            vehicle.motion.z = 0;
            double finalYawDelta = Math.max(-MAX_YAW_STEP, Math.min(MAX_YAW_STEP, RotationMatrix.clampAngle(tyaw - vehicle.orientation.angles.y)));
            vehicle.rotation.angles.set(-vehicle.orientation.angles.x * TILT_RATE, finalYawDelta, -vehicle.orientation.angles.z * TILT_RATE);
            vehicle.rudderAngleVar.setTo(0, false);
            vehicle.throttleVar.setTo(0, false);
            vehicle.brakeVar.setTo(1, false);
            vehicle.slipping = false;
            setSkidding(vehicle, false);
            return;
        }

        double dx = tx - sx;
        double dz = tz - sz;
        double dist = Math.hypot(dx, dz);
        //Ease-out deceleration curve: fast entry, firm progressive stop right at u = 1.
        double progress = 1.0 - Math.pow(1.0 - u, 2.2);
        double desiredX = sx + dx * progress;
        double desiredZ = sz + dz * progress;

        //Add subtle outward arc during a tail-out powerslide.
        if (dir != 0 && peakAngle > 0 && dist > 0.5) {
            double normalX = -dz / dist;
            double normalZ = dx / dist;
            double bow = dir * Math.min(1.5, dist * 0.14) * Math.sin(Math.PI * u) * (1.0 - u);
            desiredX += normalX * bow;
            desiredZ += normalZ * bow;
        }

        double vx = desiredX - vehicle.position.x;
        double vz = desiredZ - vehicle.position.z;
        double maxStep = Math.max(entrySpeed * DriveControls.TICK * 1.4, 1.2);
        double stepDist = Math.hypot(vx, vz);
        if (stepDist > maxStep && stepDist > 1e-6) {
            vx *= maxStep / stepDist;
            vz *= maxStep / stepDist;
        }
        vehicle.motion.x = vx / vehicle.speedFactor;
        vehicle.motion.z = vz / vehicle.speedFactor;

        //Heading: smoothly turn from start yaw to goal yaw, overlaid with dramatic tail-out slip envelope.
        double baseYaw = syaw + RotationMatrix.clampAngle(tyaw - syaw) * (1.0 - Math.pow(1.0 - u, 2.5));
        double slip = 0;
        if (dir != 0 && peakAngle > 0) {
            slip = dir * peakAngle * Math.sin(Math.PI * Math.pow(u, 0.72)) * Math.sqrt(Math.max(0, 1.0 - u));
        }
        double desiredYaw = RotationMatrix.clampAngle(baseYaw + slip);
        double yawDelta = Math.max(-MAX_YAW_STEP, Math.min(MAX_YAW_STEP, RotationMatrix.clampAngle(desiredYaw - vehicle.orientation.angles.y)));

        //Weight transfer: nose dive under braking with a gentle suspension rebound, plus outward roll during slide.
        double decelIntensity = Math.pow(Math.max(0, 1.0 - u), 1.15);
        double rebound = Math.sin(2.0 * Math.PI * u) * (1.0 - u) * 0.25;
        double targetPitch = maxPitch * (decelIntensity - rebound);
        double targetRoll = (dir != 0 && peakAngle > 0) ? -dir * maxRoll * Math.sin(Math.PI * u) : 0;
        double pitchDelta = (targetPitch - vehicle.orientation.angles.x) * TILT_RATE;
        double rollDelta = (targetRoll - vehicle.orientation.angles.z) * TILT_RATE;
        vehicle.rotation.angles.set(pitchDelta, yawDelta, rollDelta);

        //Counter-steer front wheels into the slide.
        double counterSteer = (dir != 0 && peakAngle > 0) ? -dir * Math.min(35, peakAngle * 0.55) * Math.sin(Math.PI * u) : 0;
        vehicle.rudderAngleVar.setTo(counterSteer, false);
        vehicle.throttleVar.setTo(0, false);
        vehicle.brakeVar.setTo(1, false);

        boolean activeSkid = u < 0.92;
        vehicle.slipping = activeSkid;
        setSkidding(vehicle, activeSkid);
    }

    private static Map<UUID, ScriptedState> getRouteMap(EntityVehicleF_Physics vehicle) {
        return vehicle.world.isClient() ? clientRoutes : serverRoutes;
    }

    private static void setSkidding(EntityVehicleF_Physics vehicle, boolean skidding) {
        Map<UUID, Boolean> map = vehicle.world.isClient() ? clientSkidding : serverSkidding;
        if (skidding) {
            map.put(vehicle.uniqueUUID, Boolean.TRUE);
        } else {
            map.remove(vehicle.uniqueUUID);
        }
    }

    /**Interpolated point along a {@link ScriptedRoute}.**/
    private static final class Sample {
        double x;
        double y;
        double z;
        double yaw;
        double curvature;
        double speed;
    }

    private static Sample sampleRoute(ScriptedRoute route, double along) {
        Sample out = new Sample();
        int n = route.x.length;
        if (along <= 0 || n < 2) {
            out.x = route.x[0];
            out.y = route.y[0];
            out.z = route.z[0];
            out.yaw = route.yaw[0];
            out.curvature = route.curvature[0];
            out.speed = route.speed[0];
            return out;
        }
        int last = n - 1;
        if (along >= route.distances[last]) {
            out.x = route.x[last];
            out.y = route.y[last];
            out.z = route.z[last];
            out.yaw = route.yaw[last];
            out.curvature = route.curvature[last];
            out.speed = route.speed[last];
            return out;
        }
        //Binary search for segment containing along.
        int lo = 0;
        int hi = last;
        while (lo + 1 < hi) {
            int mid = (lo + hi) >>> 1;
            if (route.distances[mid] <= along) {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        double segLen = route.distances[hi] - route.distances[lo];
        double t = segLen > 1e-6 ? (along - route.distances[lo]) / segLen : 0;
        out.x = route.x[lo] + (route.x[hi] - route.x[lo]) * t;
        out.y = route.y[lo] + (route.y[hi] - route.y[lo]) * t;
        out.z = route.z[lo] + (route.z[hi] - route.z[lo]) * t;
        out.yaw = RotationMatrix.clampAngle(route.yaw[lo] + RotationMatrix.clampAngle(route.yaw[hi] - route.yaw[lo]) * t);
        out.curvature = route.curvature[lo] + (route.curvature[hi] - route.curvature[lo]) * t;
        out.speed = route.speed[lo] + (route.speed[hi] - route.speed[lo]) * t;
        return out;
    }

    /**
     * Pure kinematic helper for computing a terminal skid duration in ticks, exposed for tests and planning.
     */
    public static double computeSkidDurationTicks(double distance, double entrySpeed, double skidBraking) {
        double speed = Math.max(3.0, entrySpeed);
        double braking = Math.max(3.0, skidBraking);
        double durationSeconds = distance > 0.5 ? Math.max(speed / braking, 2.0 * distance / Math.max(speed, 4.0)) : 0.6;
        return Math.max(MIN_SKID_TICKS, Math.min(MAX_SKID_TICKS, Math.round(durationSeconds * 20.0)));
    }
}
