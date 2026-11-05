package org.robotworkspace.phonegps;

import java.util.Iterator;
import org.json.JSONObject;
import org.json.JSONTokener;

/** Absolute geographic display controls, separate from navigation destinations. */
final class MapViewportCommand {
    static JSONObject parse(String raw) throws Exception {
        if (raw == null || raw.length() > 4096) throw new IllegalArgumentException();
        JSONTokener tokener = new JSONTokener(raw);
        Object decoded = tokener.nextValue();
        if (!(decoded instanceof JSONObject) || tokener.nextClean() != 0) throw new IllegalArgumentException();
        JSONObject value = (JSONObject) decoded;
        for (Iterator<String> keys = value.keys(); keys.hasNext();) {
            String key = keys.next();
            if (!key.matches("schema_version|request_id|zoom|offset_east_m|offset_north_m|source"))
                throw new IllegalArgumentException();
        }
        if (!(value.opt("schema_version") instanceof Number) || value.getDouble("schema_version") != 1)
            throw new IllegalArgumentException();
        Object id = value.opt("request_id"), source = value.opt("source");
        if (!(id instanceof String) || !((String) id).matches("[A-Za-z0-9_-]{1,80}")
                || !(source instanceof String) || !((String) source).matches("route_map|route_screen"))
            throw new IllegalArgumentException();
        return new JSONObject().put("schema_version", 1).put("request_id", id).put("source", source)
                .put("zoom", number(value, "zoom", 0.125, 8))
                .put("offset_east_m", number(value, "offset_east_m", -50000, 50000))
                .put("offset_north_m", number(value, "offset_north_m", -50000, 50000));
    }

    private static double number(JSONObject value, String name, double min, double max) throws Exception {
        Object raw = value.opt(name);
        if (!(raw instanceof Number)) throw new IllegalArgumentException();
        double result = ((Number) raw).doubleValue();
        if (Double.isNaN(result) || Double.isInfinite(result) || result < min || result > max)
            throw new IllegalArgumentException();
        return result;
    }
}
