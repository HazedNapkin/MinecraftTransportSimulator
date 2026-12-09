package minecrafttransportsimulator.systems.summoning;

import java.util.List;
import java.util.UUID;

import minecrafttransportsimulator.baseclasses.Point3D;
import minecrafttransportsimulator.systems.navigation.GroundAutopilot;
import minecrafttransportsimulator.systems.navigation.IDrivenVehicle;
import minecrafttransportsimulator.systems.navigation.Trailer;
import minecrafttransportsimulator.systems.navigation.VehicleDebugMarkers;
import minecrafttransportsimulator.systems.navigation.VehicleShape;

/**
 * A vehicle as a {@link VehicleSummonJob} sees it: what it drives, plus what a call needs to know and do besides, like
 * whether it's fit to come, teleporting it and flying it.  {@link WrapperSummonVehicle} is the real one.
 *
 * @author HazedNapkin
 */
interface ISummonVehicle extends IDrivenVehicle {
    /**True once it's been in the world long enough for its collision boxes to be in place, and to hitch again to whatever it was saved towing or towed by.**/
    boolean isSettled();

    /**True if a player is riding anywhere in it.**/
    boolean hasPlayerRider();

    /**The ID of the key that unlocks it, or null if it has none.**/
    UUID getKeyID();

    boolean isAircraft();

    /**True if it's an aircraft that flies itself over when called: see {@link VehiclePhone#canFlyIn}.**/
    boolean canFlyIn();

    /**True if it's broken.**/
    boolean isWrecked();

    /**True if it has an engine that isn't broken: one that drives it along the ground, or any if includeJets is set.**/
    boolean hasWorkingEngine(boolean includeJets);

    /**True if the working engines it would use, jets too if includeJets is set, need fuel, and the tank's empty.**/
    boolean isOutOfFuel(boolean includeJets);

    /**Starts every working engine that isn't running, jets too if includeJets is set.**/
    void startEngines(boolean includeJets);

    /**The pack's summon settings, each 0 if it doesn't set it: how far off to set off from in blocks, how fast to drive in in km/h, which side to pull up facing the player in degrees, and how far from them in blocks.**/
    double getSummonDistance();

    double getSummonSpeed();

    double getArrivalAngle();

    double getArrivalGap();

    /**The vehicle's default arrival mode from JSON (defaults to {@link ArrivalMode#NORMAL}).**/
    default ArrivalMode getDefaultArrivalMode() {
        return ArrivalMode.NORMAL;
    }

    /**Bitmask of arrival modes allowed for this vehicle (defaults to {@link ArrivalMode#DEFAULT_MASK}).**/
    default int getAllowedArrivalModesMask() {
        return ArrivalMode.DEFAULT_MASK;
    }

    /**Optional pack tuning fields, each 0 if unset.**/
    default double getSummonBraking() {
        return 0;
    }

    default double getSummonTurnSpeed() {
        return 0;
    }

    default double getSummonSideAcceleration() {
        return 0;
    }

    default double getSummonApproachSideBias() {
        return 0;
    }

    default double getSummonSkidSpeed() {
        return 0;
    }

    default double getSummonSkidAngle() {
        return 0;
    }

    default double getSummonSkidBraking() {
        return 0;
    }

    default double getSummonSkidDistance() {
        return 0;
    }

    default double getSummonSkidRoll() {
        return 0;
    }

    default double getSummonSkidPitch() {
        return 0;
    }

    //Scripted ground autopilot (Option A terminal skid and Option B full scripted route).

    default void startSkid(double targetX, double targetZ, double targetYaw, double entrySpeed, double skidDir, double skidAngle, double skidBraking, double skidRoll, double skidPitch) {
    }

    default void startScriptedRoute(GroundAutopilot.ScriptedRoute route, double startAlong, double startSpeed) {
    }

    default void syncScriptedRoute() {
    }

    default void setScriptedPaused(boolean paused) {
    }

    default void stopGroundAutopilot() {
    }

    default boolean isGroundAutopilotActive() {
        return false;
    }

    default boolean isGroundAutopilotFinished() {
        return true;
    }

    default double getScriptedAlong() {
        return 0;
    }

    default double getScriptedSpeed() {
        return 0;
    }

    /**Triggers optional arrival cues (brake light hold, horn chirp, headlight flash) on arrival.**/
    default void triggerArrivalCues() {
    }

    /**The point to line up opposite the player, in its local space as {x, z}: see {@link ArrivalPlanner#getAlignPoint}.**/
    double[] getAlignPoint(double arrivalAngle);

    /**True if a call has marked it as being driven, and hasn't let go of it yet.**/
    boolean isMarkedDriving();

    /**
     * Readies it for a call to drive: marks it as driven, so it's parked if the call goes without letting go, remembers
     * its simple throttle to put back, and turns simple throttle on, so MTS changes gear as it goes.
     */
    void beginDriving();

    /**Lets go of the controls, and if a call was driving it, puts its simple throttle back and unmarks it.**/
    void stopControls();

    /**Stops the controls and holds it where it is with the parking brake.  Engines are left running.**/
    void park();

    /**
     * Saves it as it would be at the position, facing the yaw and moving forwards at the speed in m/s, then removes it
     * from the world, leaving it in neither the world nor anything else until what's returned is spawned.  Anything
     * it's towing is unhitched first and left where it is, with its parking brake on, and anything towing it lets go.
     */
    Saved remove(Point3D position, double yaw, double speed);

    /**
     * Like {@link #remove}, but brings what it tows: it's saved standing at the position facing the yaw, and what it
     * tows at trailerPosition facing trailerYaw with its parking brake on, both still hitched, and both are removed on
     * this tick.  Spawning puts both back, and they hitch themselves together again a second or so later (see
     * {@link #getTowedCount()}).  If it isn't towing exactly one vehicle now, it's {@link #remove}d standing, alone.
     */
    Saved removeWithTrailer(Point3D position, double yaw, Point3D trailerPosition, double trailerYaw);

    //Towing.

    /**True if something is towing it.**/
    boolean isTowed();

    /**How many vehicles it's towing: the ones hitched to it, and down the chain whatever they tow.  0 until they're hitched.**/
    int getTowedCount();

    /**
     * What it tows, as planning sees it, if it tows exactly one vehicle that tows nothing itself, or else null.  Worked
     * out afresh each call, so keep it.
     */
    Trailer getTrailer();

    /**A name for the kind of whatever it tows, as {@link #getKind()} has it, or null if it tows nothing.**/
    String getTowedKind();

    /**Whoever is riding anywhere in whatever it tows, or null if no one is.**/
    UUID getTowedRiderID();

    /**Unhitches everything this vehicle is towing and leaves each parked where it is.**/
    void disconnectTowed();

    //Flying.  See FlightAutopilot.

    /**Flies it to the target at up to the speed, in blocks a tick, overriding its own flight.**/
    void flyTo(Point3D target, double speed);

    /**Turns it smoothly to face the yaw as it flies, whichever way it's moving.**/
    void turnTo(double yaw);

    /**Hands it back to its own flight physics.**/
    void stopFlight();

    /**True while it's being flown by {@link #flyTo}.**/
    boolean isFlown();

    /**Holds it where it is in the air until a player gets in: see {@link VehiclePhone#holdInAir}.**/
    void holdInAir();

    /**Gives an aircraft held in the air to the player who's got in: see {@link VehiclePhone#releaseHold}.**/
    void releaseHold();

    /**Takes it off hold, as a new call takes over from whatever left it in the sky, without stopping the flight.**/
    void clearHold();

    /**Raises or lowers its landing gear.**/
    void setGearUp(boolean up);

    /**True if any of its wheels are on the ground.**/
    boolean hasWheelsDown();

    //Debugging.

    /**Chat lines for the player describing the shape planning thinks it has: see {@link SummonPlanReport#getShape}.**/
    List<String> describeShape(VehicleShape shape);

    /**Log lines describing every box of the shape: see {@link SummonPlanReport#getShapeBoxes}.**/
    List<String> describeShapeBoxes(VehicleShape shape);

    /**Shows the markers on it to every client.**/
    void sendDebugMarkers(List<VehicleDebugMarkers.Marker> markers);

    /**A vehicle saved and removed to be put somewhere else.**/
    interface Saved {
        /**Spawns it where it was saved to be, and notes that's where it is.  Call once only.**/
        ISummonVehicle spawn();
    }
}
