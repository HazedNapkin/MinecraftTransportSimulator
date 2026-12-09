package minecrafttransportsimulator.baseclasses;

/**
 * A map from long keys to objects, kept in plain arrays, like {@link LongIntMap} for when the values are objects.
 * Getting allocates nothing, where a {@link java.util.HashMap} with Long keys boxes the key of every lookup.
 * Values may not be null: a null from {@link #get} means the key has none.
 * <p>
 * It doesn't remember the order keys were put in, so it has no way to go through them.  Not thread-safe.
 *
 * @author HazedNapkin
 */
public final class LongObjectMap<V> {
    /**Fewest slots a map has, and most of its slots it fills before growing, as a fraction.**/
    private static final int MIN_CAPACITY = 16;
    private static final double LOAD_FACTOR = 0.5;

    private long[] keys;
    private Object[] values;
    private int size;
    private int growAt;

    public LongObjectMap() {
        allocate(MIN_CAPACITY);
    }

    /**Returns the value for the key, or null if it has none.**/
    @SuppressWarnings("unchecked")
    public V get(long key) {
        int mask = keys.length - 1;
        for (int index = hash(key) & mask; values[index] != null; index = (index + 1) & mask) {
            if (keys[index] == key) {
                return (V) values[index];
            }
        }
        return null;
    }

    /**Sets the value for the key, replacing any it had.  The value may not be null.**/
    public void put(long key, V value) {
        if (value == null) {
            throw new IllegalArgumentException("LongObjectMap can't hold null values");
        }
        int mask = keys.length - 1;
        int index = hash(key) & mask;
        while (values[index] != null) {
            if (keys[index] == key) {
                values[index] = value;
                return;
            }
            index = (index + 1) & mask;
        }
        keys[index] = key;
        values[index] = value;
        if (++size > growAt) {
            grow();
        }
    }

    public int size() {
        return size;
    }

    private void allocate(int capacity) {
        keys = new long[capacity];
        values = new Object[capacity];
        growAt = (int) (capacity * LOAD_FACTOR);
    }

    /**Doubles the slots and puts every key back.**/
    private void grow() {
        long[] oldKeys = keys;
        Object[] oldValues = values;
        allocate(keys.length * 2);
        int mask = keys.length - 1;
        for (int i = 0; i < oldKeys.length; ++i) {
            if (oldValues[i] != null) {
                int index = hash(oldKeys[i]) & mask;
                while (values[index] != null) {
                    index = (index + 1) & mask;
                }
                keys[index] = oldKeys[i];
                values[index] = oldValues[i];
            }
        }
    }

    /**Spreads the key's bits over the slot index, as {@link LongIntMap} does.**/
    private static int hash(long key) {
        key ^= key >>> 33;
        key *= 0xFF51AFD7ED558CCDL;
        key ^= key >>> 33;
        return (int) key;
    }
}
