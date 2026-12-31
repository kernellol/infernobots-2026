package org.firstinspires.ftc.teamcode;

import java.util.ArrayList;
import java.util.List;

public class Intermap {

    public static class KeyValuePair {
        public final double key;
        public final double value;

        public KeyValuePair(double key, double value) {
            this.key = key;
            this.value = value;
        }
    }

    public static KeyValuePair pair(double key, double value) {
        return new KeyValuePair(key, value);
    }

    ArrayList<Double> keys = new ArrayList<>();
    ArrayList<Double> values = new ArrayList<>();

    public Intermap() {}

    public Intermap(KeyValuePair... pairs) {
        if (pairs != null) {
            for (KeyValuePair p : pairs) {
                if (p != null) {
                    add(p.key, p.value);
                }
            }
        }
    }

    public Intermap(List<Double> keys, List<Double> values) {
        if (keys != null && values != null) {
            int count = Math.min(keys.size(), values.size());
            for (int i = 0; i < count; i++) {
                add(keys.get(i), values.get(i));
            }
        }
    }

    public Intermap(double[] keys, double[] values) {
        if (keys != null && values != null) {
            int count = Math.min(keys.length, values.length);
            for (int i = 0; i < count; i++) {
                add(keys[i], values[i]);
            }
        }
    }

    public void add(double k, double v) {
        keys.add(k);
        values.add(v);
    }

    public void add(KeyValuePair pair) {
        if (pair != null) {
            add(pair.key, pair.value);
        }
    }

    public boolean isEmpty() {
        return keys.isEmpty();
    }

    public int size() {
        return keys.size();
    }

    public double getKey(int index) {
        return keys.get(index);
    }

    public double getValue(int index) {
        return values.get(index);
    }

    public ArrayList<Double> getKeys() {
        return keys;
    }

    public ArrayList<Double> getValues() {
        return values;
    }

    public void clear() {
        keys.clear();
        values.clear();
    }

    // Simple bubble sort to keep keys and values in sync
    private void sort(ArrayList<Double> keys, ArrayList<Double> values) {
        for (int i = 0; i < keys.size() - 1; i++) {
            for (int j = 0; j < keys.size() - i - 1; j++) {
                if (keys.get(j) > keys.get(j + 1)) {
                    double tempKey = keys.get(j);
                    double tempValue = values.get(j);
                    keys.set(j, keys.get(j + 1));
                    values.set(j, values.get(j + 1));
                    keys.set(j + 1, tempKey);
                    values.set(j + 1, tempValue);
                }
            }
        }
    }

    // Get interpolated value with default fallback if empty
    public double get(double key, double defaultValue) {
        if (keys.isEmpty()) {
            return defaultValue;
        }
        return get(key);
    }

    // Get interpolated value
    public double get(double key) {
        sort(keys, values);

        if (keys.isEmpty()) {
            throw new IllegalStateException("LUT is empty");
        }

        // Exact match
        if (keys.contains(key)) {
            return values.get(keys.indexOf(key));
        }

        // Linear interpolation
        for (int i = 0; i < keys.size() - 1; i++) {
            if (key > keys.get(i) && key < keys.get(i + 1)) {
                double slope = (values.get(i + 1) - values.get(i)) / (keys.get(i + 1) - keys.get(i));
                return values.get(i) + slope * (key - keys.get(i));
            }
        }

        // Extrapolation (clamping)
        if (key < keys.get(0)) {
            return values.get(0);
        }
        return values.get(values.size() - 1);
    }
}
