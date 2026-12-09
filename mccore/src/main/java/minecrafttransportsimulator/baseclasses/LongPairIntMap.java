package minecrafttransportsimulator.baseclasses;

import java.util.Arrays;

/**
 * A map from pairs of long keys to int values, kept in plain arrays, like {@link LongIntMap} for answers that need
 * two keys, such as a block position and a height range in it.  Putting and getting allocate nothing, where a map of
 * maps would box both keys and make a map for every first key.
 * <p>
 * It doesn't remember the order keys were put in, so it has no way to go through them.  Not thread-safe.
 *
 * @author HazedNapkin
 */
public final class LongPairIntMap {
    /**Fewest slots a map has, and most of its slots it fills before growing, as a fraction.**/
    private static final int MIN_CAPACITY = 16;
    private static final double LOAD_FACTOR = 0.5;

    private long[] firstKeys;
    private long[] secondKeys;
    private int[] values;
    private boolean[] used;
    private int size;
    private int growAt;

    public LongPairIntMap() {
        allocate(MIN_CAPACITY);
    }

    /**Returns the value for the pair of keys, or missing if it has none.**/
    public int get(long first, long second, int missing) {
        int mask = values.length - 1;
        for (int index = hash(first, second) & mask; used[index]; index = (index + 1) & mask) {
            if (firstKeys[index] == first && secondKeys[index] == second) {
                return values[index];
            }
        }
        return missing;
    }

    /**Sets the value for the pair of keys, replacing any it had.**/
    public void put(long first, long second, int value) {
        int mask = values.length - 1;
        int index = hash(first, second) & mask;
        while (used[index]) {
            if (firstKeys[index] == first && secondKeys[index] == second) {
                values[index] = value;
                return;
            }
            index = (index + 1) & mask;
        }
        used[index] = true;
        firstKeys[index] = first;
        secondKeys[index] = second;
        values[index] = value;
        if (++size > growAt) {
            grow();
        }
    }

    public int size() {
        return size;
    }

    /**Removes every pair of keys, keeping the room they took for whatever's put next.**/
    public void clear() {
        Arrays.fill(used, false);
        size = 0;
    }

    private void allocate(int capacity) {
        firstKeys = new long[capacity];
        secondKeys = new long[capacity];
        values = new int[capacity];
        used = new boolean[capacity];
        growAt = (int) (capacity * LOAD_FACTOR);
    }

    /**Doubles the slots and puts every pair of keys back.**/
    private void grow() {
        long[] oldFirstKeys = firstKeys;
        long[] oldSecondKeys = secondKeys;
        int[] oldValues = values;
        boolean[] oldUsed = used;
        allocate(values.length * 2);
        int mask = values.length - 1;
        for (int i = 0; i < oldValues.length; ++i) {
            if (oldUsed[i]) {
                int index = hash(oldFirstKeys[i], oldSecondKeys[i]) & mask;
                while (used[index]) {
                    index = (index + 1) & mask;
                }
                used[index] = true;
                firstKeys[index] = oldFirstKeys[i];
                secondKeys[index] = oldSecondKeys[i];
                values[index] = oldValues[i];
            }
        }
    }

    /**Spreads the bits of both keys over the slot index, as {@link LongIntMap} does for one.**/
    private static int hash(long first, long second) {
        long key = first * 0x9E3779B97F4A7C15L + second;
        key ^= key >>> 33;
        key *= 0xFF51AFD7ED558CCDL;
        key ^= key >>> 33;
        return (int) key;
    }
}
