package minecrafttransportsimulator.systems.summoning;

import java.util.List;

import minecrafttransportsimulator.systems.LanguageSystem;
import minecrafttransportsimulator.systems.LanguageSystem.LanguageEntry;

/**
 * How a ground vehicle arrives when called with a vehicle phone.
 * <ul>
 *   <li>{@link #NORMAL}: drives in with the vehicle's real throttle, brakes, steering and gears, pulling up smoothly.</li>
 *   <li>{@link #SKID}: approaches at higher speed with real controls, then hands off the final stretch to a scripted
 *       powerslide / skid-to-stop synced on both client and server.</li>
 *   <li>{@link #SCRIPTED}: follows the entire planned route with synced kinematic motion, corner drifting and a
 *       terminal skid-to-stop.</li>
 * </ul>
 *
 * @author HazedNapkin
 */
public enum ArrivalMode {
    NORMAL("normal", LanguageSystem.GUI_PHONE_MODE_NORMAL),
    SKID("skid", LanguageSystem.GUI_PHONE_MODE_SKID),
    SCRIPTED("scripted", LanguageSystem.GUI_PHONE_MODE_SCRIPTED);

    /**Bitmask with only {@link #NORMAL} enabled, the default when a pack sets nothing.**/
    public static final int DEFAULT_MASK = 1 << NORMAL.ordinal();
    /**Bitmask of every mode.**/
    public static final int ALL_MASK = (1 << NORMAL.ordinal()) | (1 << SKID.ordinal()) | (1 << SCRIPTED.ordinal());

    public final String id;
    public final LanguageEntry label;

    ArrivalMode(String id, LanguageEntry label) {
        this.id = id;
        this.label = label;
    }

    /**The bit representing this mode in an allowed-modes bitmask.**/
    public int bit() {
        return 1 << ordinal();
    }

    /**True if this mode is enabled in the given bitmask.**/
    public boolean isAllowedIn(int mask) {
        return (mask & bit()) != 0;
    }

    /**Parses a mode name from JSON or NBT, case-insensitively, returning {@link #NORMAL} if unknown or null.**/
    public static ArrivalMode fromId(String id) {
        if (id != null) {
            String trimmed = id.trim();
            for (ArrivalMode mode : values()) {
                if (mode.id.equalsIgnoreCase(trimmed)) {
                    return mode;
                }
            }
        }
        return NORMAL;
    }

    /**
     * Builds an allowed-modes bitmask from a pack's default mode name and allowed mode list.
     * If the list is null or empty, only the default mode is enabled (which defaults to {@link #NORMAL},
     * with no skid arrivals enabled).  The default mode is always included in the returned mask.
     */
    public static int maskFromDefinition(String defaultModeName, List<String> allowedNames) {
        ArrivalMode defaultMode = fromId(defaultModeName);
        int mask = defaultMode.bit();
        if (allowedNames != null) {
            for (String name : allowedNames) {
                if (name != null) {
                    String trimmed = name.trim();
                    for (ArrivalMode mode : values()) {
                        if (mode.id.equalsIgnoreCase(trimmed)) {
                            mask |= mode.bit();
                            break;
                        }
                    }
                }
            }
        }
        return mask;
    }

    /**Sanitizes a bitmask so at least {@link #NORMAL} is always present if the mask is empty.**/
    public static int sanitizeMask(int mask) {
        int clean = mask & ALL_MASK;
        return clean != 0 ? clean : DEFAULT_MASK;
    }

    /**Returns how many modes are enabled in the bitmask.**/
    public static int countAllowed(int mask) {
        return Integer.bitCount(sanitizeMask(mask));
    }

    /**Returns this mode if allowed in the mask, else the fallback if allowed, else the first allowed mode.**/
    public ArrivalMode resolveAllowed(int mask, ArrivalMode fallback) {
        int clean = sanitizeMask(mask);
        if (isAllowedIn(clean)) {
            return this;
        }
        if (fallback != null && fallback.isAllowedIn(clean)) {
            return fallback;
        }
        for (ArrivalMode mode : values()) {
            if (mode.isAllowedIn(clean)) {
                return mode;
            }
        }
        return NORMAL;
    }

    /**Returns the next enabled mode after this one in enum order, wrapping around.**/
    public ArrivalMode nextAllowed(int mask) {
        int clean = sanitizeMask(mask);
        ArrivalMode[] all = values();
        for (int i = 1; i <= all.length; ++i) {
            ArrivalMode candidate = all[(ordinal() + i) % all.length];
            if (candidate.isAllowedIn(clean)) {
                return candidate;
            }
        }
        return this;
    }
}
