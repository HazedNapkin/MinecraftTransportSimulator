package minecrafttransportsimulator.baseclasses;

import static org.junit.Assert.assertEquals;

import java.util.HashMap;
import java.util.Map;
import java.util.Random;
import org.junit.Test;

/**
 * Checks the primitive maps give the same answers as a {@link HashMap} would, over enough keys to make them grow
 * many times, with keys packed like block positions, which differ in only a few bits, and keys put more than once.
 *
 * @author HazedNapkin
 */
public class PrimitiveMapTest {
    private static final int KEYS = 50000;

    /**A key like a packed block position near the origin, so many share most of their bits.**/
    private static long nextKey(Random random) {
        long x = random.nextInt(200) - 100;
        long z = random.nextInt(200) - 100;
        long y = random.nextInt(8);
        return ((x & 0x3FFFFFF) << 38) | ((z & 0x3FFFFFF) << 12) | y;
    }

    @Test
    public void longIntMapMatchesHashMap() {
        Random random = new Random(1);
        LongIntMap map = new LongIntMap();
        Map<Long, Integer> expected = new HashMap<>();
        for (int i = 0; i < KEYS; ++i) {
            long key = nextKey(random);
            int value = random.nextInt();
            map.put(key, value);
            expected.put(key, value);
        }
        assertEquals(expected.size(), map.size());
        for (int i = 0; i < KEYS; ++i) {
            long key = nextKey(random);
            Integer value = expected.get(key);
            assertEquals(value != null ? value : -7, map.get(key, -7));
            assertEquals(value != null, map.containsKey(key));
        }
        map.clear();
        assertEquals(0, map.size());
        for (long key : expected.keySet()) {
            assertEquals(-7, map.get(key, -7));
        }
    }

    @Test
    public void longPairIntMapMatchesHashMap() {
        Random random = new Random(2);
        LongPairIntMap map = new LongPairIntMap();
        Map<String, Integer> expected = new HashMap<>();
        for (int i = 0; i < KEYS; ++i) {
            long first = nextKey(random);
            long second = random.nextInt(6) - 3;
            int value = random.nextInt();
            map.put(first, second, value);
            expected.put(first + "/" + second, value);
        }
        assertEquals(expected.size(), map.size());
        for (int i = 0; i < KEYS; ++i) {
            long first = nextKey(random);
            long second = random.nextInt(6) - 3;
            Integer value = expected.get(first + "/" + second);
            assertEquals(value != null ? value : -7, map.get(first, second, -7));
        }
        map.clear();
        assertEquals(0, map.size());
        assertEquals(-7, map.get(nextKey(random), 0, -7));
    }

    @Test
    public void longObjectMapMatchesHashMap() {
        Random random = new Random(3);
        LongObjectMap<String> map = new LongObjectMap<>();
        Map<Long, String> expected = new HashMap<>();
        for (int i = 0; i < KEYS; ++i) {
            long key = nextKey(random);
            String value = Integer.toString(random.nextInt());
            map.put(key, value);
            expected.put(key, value);
        }
        assertEquals(expected.size(), map.size());
        for (int i = 0; i < KEYS; ++i) {
            long key = nextKey(random);
            assertEquals(expected.get(key), map.get(key));
        }
    }
}
