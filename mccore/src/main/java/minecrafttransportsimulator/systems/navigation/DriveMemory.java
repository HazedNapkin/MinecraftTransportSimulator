package minecrafttransportsimulator.systems.navigation;

import java.util.HashMap;
import java.util.Map;

/**
 * What drives have learnt of how kinds of vehicle brake and slow on their own, kept in memory by a name for each kind,
 * so the next drive of one plans to brake no harder than it can from the start, rather than finding out as it stops.
 * A vehicle whose brakes are weaker than a drive plans on is already going too fast by the time {@link DriveControls}
 * finds out, so the first drive of a kind may stop late, but later ones plan to brake gently enough and stop where they
 * should.
 * <p>
 * It's only used for planning: each drive's controls still learn the vehicle for themselves, as starting them from what
 * was learnt before made no stop better and some later, and what each drive learns replaces what was remembered.
 * Nothing is saved, so it starts afresh with the server.
 *
 * @author HazedNapkin
 */
public final class DriveMemory {
    /**Most kinds of vehicle remembered.  It's cleared when full, as a server with more kinds than this summoned is rare.**/
    private static final int MAX_KINDS = 256;

    /**What's been learnt of each kind: {braking, coasting} in m/s per second, either NaN if not learnt.**/
    private final Map<String, double[]> kinds = new HashMap<>();

    /**Remembers what the drive has learnt of the kind of vehicle, as far as it's learnt enough of it to count.**/
    public void remember(String kind, DriveControls driver) {
        boolean braking = driver.hasLearntBraking();
        boolean coasting = driver.hasLearntCoasting();
        if (!braking && !coasting) {
            return;
        }
        double[] learnt = kinds.get(kind);
        if (learnt == null) {
            if (kinds.size() >= MAX_KINDS) {
                kinds.clear();
            }
            learnt = new double[] { Double.NaN, Double.NaN };
            kinds.put(kind, learnt);
        }
        if (braking) {
            learnt[0] = driver.getBraking();
        }
        if (coasting) {
            learnt[1] = driver.getCoasting();
        }
    }

    /**What's been learnt of how hard the kind of vehicle's full brakes slow it, in m/s per second, or NaN if nothing.**/
    public double getBraking(String kind) {
        double[] learnt = kinds.get(kind);
        return learnt != null ? learnt[0] : Double.NaN;
    }

    /**What's been learnt of how fast the kind of vehicle slows on its own, in m/s per second, or NaN if nothing.**/
    public double getCoasting(String kind) {
        double[] learnt = kinds.get(kind);
        return learnt != null ? learnt[1] : Double.NaN;
    }

    /**
     * How hard to plan to brake, in m/s per second, for the kind of vehicle: what's planned, unless what's been learnt
     * says it can't count on that.  See {@link DriveControls#getPlannedBraking}.
     */
    public double getPlannedBraking(String kind, double planned) {
        double braking = getBraking(kind);
        if (Double.isNaN(braking)) {
            return planned;
        }
        double coasting = getCoasting(kind);
        return DriveControls.getPlannedBraking(planned, braking, Double.isNaN(coasting) ? DriveControls.INITIAL_COASTING : coasting);
    }

    /**Forgets everything learnt.**/
    public void clear() {
        kinds.clear();
    }
}
