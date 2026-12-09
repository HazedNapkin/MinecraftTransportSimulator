package minecrafttransportsimulator.baseclasses;

import java.util.Arrays;

/**
 * A map from long keys to int values, kept in plain arrays.  Unlike a {@link java.util.HashMap} of Long to Integer,
 * putting and getting allocate nothing, as no key or value is boxed and there are no entry objects.  It's for code
 * that caches a lot of small answers by a packed key, like block positions, and asks for them very often.
 * <p>
 * It doesn't remember the order keys were put in, so it has no way to go through them.  Not thread-safe.
 *
 * @author HazedNapkin
 */
public final class LongIntMap {
    /**Fewest slots a map has, and most of its slots it fills before growing, as a fraction.**/
    private static final int MIN_CAPACITY = 16;
    private static final double LOAD_FACTOR = 0.5;

    private long[] keys;
    private int[] values;
    private boolean[] used;
    private int size;
    private int growAt;

    public LongIntMap() {
        allocate(MIN_CAPACITY);
    }

    /**Returns the value for the key, or missing if it has none.**/
    public int get(long key, int missing) {
        int mask = keys.length - 1;
        for (int index = hash(key) & mask; used[index]; index = (index + 1) & mask) {
            if (keys[index] == key) {
                return values[index];
            }
        }
        return missing;
    }

    public boolean containsKey(long key) {
        int mask = keys.length - 1;
        for (int index = hash(key) & mask; used[index]; index = (index + 1) & mask) {
            if (keys[index] == key) {
                return true;
            }
        }
        return false;
    }

    /**Sets the value for the key, replacing any it had.**/
    public void put(long key, int value) {
        int mask = keys.length - 1;
        int index = hash(key) & mask;
        while (used[index]) {
            if (keys[index] == key) {
                values[index] = value;
                return;
            }
            index = (index + 1) & mask;
        }
        used[index] = true;
        keys[index] = key;
        values[index] = value;
        if (++size > growAt) {
            grow();
        }
    }

    public int size() {
        return size;
    }

    /**Removes every key, keeping the room they took for whatever's put next.**/
    public void clear() {
        Arrays.fill(used, false);
        size = 0;
    }

    private void allocate(int capacity) {
        keys = new long[capacity];
        values = new int[capacity];
        used = new boolean[capacity];
        growAt = (int) (capacity * LOAD_FACTOR);
    }

    /**Doubles the slots and puts every key back.**/
    private void grow() {
        long[] oldKeys = keys;
        int[] oldValues = values;
        boolean[] oldUsed = used;
        allocate(keys.length * 2);
        int mask = keys.length - 1;
        for (int i = 0; i < oldKeys.length; ++i) {
            if (oldUsed[i]) {
                int index = hash(oldKeys[i]) & mask;
                while (used[index]) {
                    index = (index + 1) & mask;
                }
                used[index] = true;
                keys[index] = oldKeys[i];
                values[index] = oldValues[i];
            }
        }
    }

    /**
     * Spreads the key's bits over the slot index, as packed keys like block positions differ mostly in a few bits
     * that would otherwise land many in the same slots.
     */
    private static int hash(long key) {
        key ^= key >>> 33;
        key *= 0xFF51AFD7ED558CCDL;
        key ^= key >>> 33;
        return (int) key;
    }
}
