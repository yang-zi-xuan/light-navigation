package org.robotworkspace.phonegps;

import org.json.JSONArray;
import org.json.JSONException;
import org.json.JSONObject;
import java.io.ByteArrayOutputStream;
import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.IOException;
import java.math.BigDecimal;
import java.security.MessageDigest;
import java.util.ArrayList;
import java.util.HashSet;
import java.util.Iterator;
import java.util.List;
import java.util.Set;
import java.util.TreeSet;

/** App-private, content-versioned walking routes. No planner or movement side effects. */
final class RouteStore {
    static final int MAX_BYTES = 8 * 1024 * 1024;
    static final int MAX_RECORDS = 100;
    private static final Object LOCK = new Object();
    private final File filesDir;

    RouteStore(File filesDir) {
        if (filesDir == null) throw new IllegalArgumentException("Missing private files directory");
        this.filesDir = filesDir;
    }

    JSONObject save(String name, AmapClient.Point origin, AmapClient.Point destination,
                    List<AmapClient.Point> waypoints, RouteModel route) throws IOException, JSONException {
        if (origin == null || destination == null || route == null)
            throw new JSONException("Missing route");
        if (waypoints != null && waypoints.size() > 8) throw new JSONException("At most eight waypoints are supported");
        JSONArray via = new JSONArray();
        if (waypoints != null) for (AmapClient.Point point : waypoints) {
            if (point == null) throw new JSONException("Invalid waypoint");
            via.put(pair(point));
        }
        JSONObject candidate = new JSONObject().put("coordinate_system", "gcj02")
                .put("origin", pair(origin)).put("destination", pair(destination)).put("waypoints", via)
                .put("walking", walking(route)).put("amap_route", route.toJson());
        return persist(normalize(candidate, name));
    }

    JSONArray list() throws IOException, JSONException {
        synchronized (LOCK) { return readIndex(); }
    }

    JSONObject load(String id) throws IOException, JSONException {
        checkId(id);
        synchronized (LOCK) {
            JSONArray index = readIndex();
            boolean found = false;
            for (int i = 0; i < index.length(); i++) if (id.equals(index.getJSONObject(i).getString("route_id"))) found = true;
            if (!found) throw new IOException("Saved route not found");
            JSONObject record = new JSONObject(readText(recordFile(id)));
            JSONObject normalized = normalize(record, null);
            if (!id.equals(normalized.getString("route_id"))) throw new JSONException("Route identity mismatch");
            return normalized;
        }
    }

    void delete(String id) throws IOException, JSONException {
        checkId(id);
        synchronized (LOCK) {
            JSONArray old = readIndex(), next = new JSONArray();
            boolean found = false;
            for (int i = 0; i < old.length(); i++) {
                JSONObject item = old.getJSONObject(i);
                if (id.equals(item.getString("route_id"))) found = true;
                else next.put(item);
            }
            if (!found) return;
            File file = recordFile(id);
            atomicWrite(indexFile(), next.toString());
            if (file.exists() && !file.delete()) throw new IOException("Unable to remove saved route file");
        }
    }

    JSONObject importRoute(JSONObject argusOrSavedRoute, String name) throws IOException, JSONException {
        // Finish every validation and normalization before touching history.
        return persist(normalize(argusOrSavedRoute, name));
    }

    static RouteModel model(JSONObject savedRecord) throws JSONException {
        return RouteModel.parse(normalize(savedRecord, null).getJSONObject("amap_route"));
    }

    static List<AmapClient.Point> parseWaypoints(JSONArray array) throws JSONException {
        ArrayList<AmapClient.Point> result = new ArrayList<AmapClient.Point>();
        if (array == null) return result;
        if (array.length() > 8) throw new JSONException("At most eight waypoints are supported");
        for (int i = 0; i < array.length(); i++) result.add(point(array.get(i)));
        return result;
    }

    private JSONObject persist(JSONObject record) throws IOException, JSONException {
        synchronized (LOCK) {
            JSONArray old = readIndex();
            String id = record.getString("route_id");
            for (int i = 0; i < old.length(); i++) {
                JSONObject previous = old.getJSONObject(i);
                if (id.equals(previous.getString("route_id"))) {
                    // Names and times do not create another content version.
                    record.put("created_at_unix_ms", previous.getLong("created_at_unix_ms"));
                    break;
                }
            }
            JSONArray next = new JSONArray(), evicted = new JSONArray();
            next.put(summary(record));
            for (int i = 0; i < old.length(); i++) {
                JSONObject item = old.getJSONObject(i);
                if (id.equals(item.getString("route_id"))) continue;
                if (next.length() < MAX_RECORDS) next.put(item);
                else evicted.put(item);
            }
            // If either write fails, no previous route has been evicted.
            atomicWrite(recordFile(id), record.toString());
            atomicWrite(indexFile(), next.toString());
            for (int i = 0; i < evicted.length(); i++) {
                File file = recordFile(evicted.getJSONObject(i).getString("route_id"));
                if (file.exists()) file.delete(); // An unindexed orphan cannot replace an active route.
            }
            return new JSONObject(record.toString());
        }
    }

    private static JSONObject normalize(JSONObject input, String nameOverride) throws JSONException {
        try {
            if (input == null) throw new JSONException("Missing route record");
            bounded(input.toString());
            rejectPartial(input);
            if (input.has("schema_version") && number(input.get("schema_version"), 0) != 1)
                throw new JSONException("Unsupported route schema");
            if (input.has("coordinate_system") && !"gcj02".equals(input.get("coordinate_system")))
                throw new JSONException("Only GCJ02 routes can be imported");
            AmapClient.Point origin = point(input.get("origin")), destination = point(input.get("destination"));
            List<AmapClient.Point> via = parseWaypoints(input.has("waypoints") ? input.getJSONArray("waypoints") : null);
            JSONObject walk = input.getJSONObject("walking");
            rejectPartial(walk);
            double distance = number(walk.get("distance_m"), 0), duration = number(walk.get("duration_s"), 0);
            JSONArray rawPath = walk.getJSONArray("path");
            if (rawPath.length() < 2 || rawPath.length() > 100000) throw new JSONException("Invalid walking path size");
            ArrayList<AmapClient.Point> path = new ArrayList<AmapClient.Point>();
            for (int i = 0; i < rawPath.length(); i++) path.add(point(rawPath.get(i)));
            // Road snapping may move endpoints slightly; a remote/unrelated
            // endpoint indicates an incomplete or incorrectly labelled route.
            if (RouteModel.distance(origin, path.get(0)) > 500
                    || RouteModel.distance(destination, path.get(path.size() - 1)) > 500)
                throw new JSONException("Walking path does not connect the declared endpoints");
            JSONArray actions = sanitizeActions(walk.has("actions") ? walk.getJSONArray("actions") : new JSONArray());
            RouteModel route;
            if (input.has("amap_route") && !input.isNull("amap_route")) {
                JSONObject amap = input.getJSONObject("amap_route");
                rejectPartial(amap);
                if (amap.has("status") && !"1".equals(String.valueOf(amap.get("status"))))
                    throw new JSONException("Unsuccessful AMap route");
                route = RouteModel.parse(amap);
                JSONObject normalizedWalk = walking(route);
                if (Math.abs(route.distance - distance) > 0.01 || Math.abs(route.duration - duration) > 0.01
                        || !samePath(path, normalizedWalk.getJSONArray("path"))
                        || !canonical(actions).equals(canonical(normalizedWalk.getJSONArray("actions"))))
                    throw new JSONException("Saved walking path and step geometry disagree");
            } else route = fromArgus(path, actions, distance, duration);
            JSONObject cleanWalk = walking(route);
            JSONArray cleanVia = new JSONArray();
            for (AmapClient.Point value : via) cleanVia.put(pair(value));
            JSONObject content = new JSONObject().put("coordinate_system", "gcj02")
                    .put("origin", pair(origin)).put("destination", pair(destination)).put("waypoints", cleanVia)
                    .put("walking", cleanWalk).put("amap_route", route.toJson());
            String version = hash(canonical(content));
            String id = "r_" + version;
            // A persisted record's hash is an integrity check, not a trusted label.
            if (input.has("route_version") && !version.equals(input.getString("route_version")))
                throw new JSONException("Route content version mismatch");
            if (input.has("route_id") && !id.equals(input.getString("route_id")))
                throw new JSONException("Route identity mismatch");
            long created = System.currentTimeMillis();
            if (input.has("created_at_unix_ms")) {
                double value = number(input.get("created_at_unix_ms"), 0);
                if (value != Math.rint(value) || value > Long.MAX_VALUE) throw new JSONException("Invalid route timestamp");
                created = (long) value;
            }
            String name = nameOverride != null && !nameOverride.trim().isEmpty() ? nameOverride
                    : input.has("name") ? input.getString("name") : "步行路线";
            name = cleanText(name, 200).trim();
            if (name.isEmpty()) name = "步行路线";
            content.put("schema_version", 1).put("route_id", id).put("route_version", version)
                    .put("name", name).put("created_at_unix_ms", created);
            bounded(content.toString());
            return content;
        } catch (JSONException e) { throw e; }
        catch (Exception e) { throw new JSONException("Invalid walking route record"); }
    }

    private static JSONArray sanitizeActions(JSONArray items) throws JSONException {
        if (items.length() > 5000) throw new JSONException("Too many walking actions");
        JSONArray result = new JSONArray();
        for (int i = 0; i < items.length(); i++) {
            JSONObject item = items.getJSONObject(i);
            rejectPartial(item);
            result.put(new JSONObject().put("distance_m", number(item.get("distance_m"), 0))
                    .put("instruction", cleanText(text(item, "instruction"), 2000))
                    .put("main_action", actionValue(item, "main_action"))
                    .put("assistant_action", actionValue(item, "assistant_action")));
        }
        return result;
    }

    private static RouteModel fromArgus(List<AmapClient.Point> path, JSONArray actions,
                                        double distance, double duration) throws JSONException {
        JSONArray steps = new JSONArray();
        if (actions.length() == 0) {
            steps.put(new JSONObject().put("polyline", polyline(path)).put("distance", distance)
                    .put("duration", duration));
        } else {
            double[] arcs = new double[path.size()];
            for (int i = 1; i < path.size(); i++) arcs[i] = arcs[i - 1] + RouteModel.distance(path.get(i - 1), path.get(i));
            double total = 0;
            for (int i = 0; i < actions.length(); i++) total += actions.getJSONObject(i).getDouble("distance_m");
            if (!RouteModel.finite(total) || total <= 0) throw new JSONException("Walking actions do not describe a complete path");
            double consumed = 0, previousArc = 0;
            int pointIndex = 1;
            for (int i = 0; i < actions.length(); i++) {
                JSONObject action = actions.getJSONObject(i);
                double stepDistance = action.getDouble("distance_m");
                consumed += stepDistance;
                double endArc = i == actions.length() - 1 ? arcs[arcs.length - 1]
                        : arcs[arcs.length - 1] * consumed / total;
                ArrayList<AmapClient.Point> points = new ArrayList<AmapClient.Point>();
                points.add(pointAt(path, arcs, previousArc));
                while (pointIndex < path.size() && arcs[pointIndex] <= previousArc) pointIndex++;
                while (pointIndex < path.size() && arcs[pointIndex] < endArc) points.add(path.get(pointIndex++));
                if (endArc > previousArc) points.add(pointAt(path, arcs, endArc));
                steps.put(new JSONObject().put("polyline", polyline(points)).put("distance", stepDistance)
                        .put("duration", duration * stepDistance / total)
                        .put("instruction", action.getString("instruction")).put("action", action.get("main_action"))
                        .put("assistant_action", action.get("assistant_action")));
                previousArc = endArc;
            }
        }
        JSONObject route = new JSONObject().put("paths", new JSONArray().put(new JSONObject()
                .put("distance", distance).put("duration", duration).put("steps", steps)));
        return RouteModel.parse(new JSONObject().put("route", route));
    }

    private static AmapClient.Point pointAt(List<AmapClient.Point> points, double[] arcs, double at) {
        int low = 0, high = arcs.length - 1;
        while (low < high) {
            int mid = (low + high) / 2;
            if (arcs[mid] < at) low = mid + 1; else high = mid;
        }
        if (low == 0) return points.get(0);
        AmapClient.Point a = points.get(low - 1), b = points.get(low);
        double span = arcs[low] - arcs[low - 1];
        double fraction = span <= 0 ? 0 : Math.max(0, Math.min(1, (at - arcs[low - 1]) / span));
        return new AmapClient.Point(a.lon + (b.lon - a.lon) * fraction, a.lat + (b.lat - a.lat) * fraction);
    }

    private static JSONObject walking(RouteModel route) throws JSONException {
        RouteModel safe = RouteModel.parse(route.toJson());
        JSONArray path = new JSONArray(), actions = new JSONArray();
        AmapClient.Point previous = null;
        for (RouteModel.Step step : safe.steps) {
            for (AmapClient.Point point : step.points) {
                if (previous == null || point.lon != previous.lon || point.lat != previous.lat) path.put(pair(point));
                previous = point;
            }
            actions.put(new JSONObject().put("distance_m", step.distance >= 0 ? step.distance : step.end - step.start)
                    .put("instruction", step.instruction).put("main_action", step.actionValue)
                    .put("assistant_action", step.assistantValue));
        }
        return new JSONObject().put("distance_m", safe.distance).put("duration_s", safe.duration)
                .put("path", path).put("actions", actions);
    }

    private static boolean samePath(List<AmapClient.Point> expected, JSONArray actual) throws JSONException {
        ArrayList<AmapClient.Point> unique = new ArrayList<AmapClient.Point>();
        AmapClient.Point previous = null;
        for (AmapClient.Point p : expected) {
            if (previous == null || p.lon != previous.lon || p.lat != previous.lat) unique.add(p);
            previous = p;
        }
        if (unique.size() != actual.length()) return false;
        for (int i = 0; i < actual.length(); i++) if (RouteModel.distance(unique.get(i), point(actual.get(i))) > 0.01) return false;
        return true;
    }

    private JSONArray readIndex() throws IOException, JSONException {
        File file = indexFile();
        if (!file.exists()) return new JSONArray();
        JSONArray raw = new JSONArray(readText(file)), clean = new JSONArray();
        if (raw.length() > MAX_RECORDS) throw new JSONException("Route index exceeds history limit");
        Set<String> ids = new HashSet<String>();
        for (int i = 0; i < raw.length(); i++) {
            JSONObject item = raw.getJSONObject(i);
            String id = item.getString("route_id"), version = item.getString("route_version");
            checkId(id);
            if (!version.matches("[a-f0-9]{64}") || !ids.add(id)) throw new JSONException("Invalid route index");
            double timestamp = number(item.get("created_at_unix_ms"), 0);
            if (timestamp != Math.rint(timestamp) || timestamp > Long.MAX_VALUE) throw new JSONException("Invalid route timestamp");
            JSONArray via = new JSONArray();
            for (AmapClient.Point p : parseWaypoints(item.getJSONArray("waypoints"))) via.put(pair(p));
            clean.put(new JSONObject().put("route_id", id).put("route_version", version)
                    .put("name", cleanText(item.getString("name"), 200)).put("created_at_unix_ms", (long) timestamp)
                    .put("distance_m", number(item.get("distance_m"), 0)).put("duration_s", number(item.get("duration_s"), 0))
                    .put("destination", pair(point(item.get("destination")))).put("waypoints", via));
        }
        return clean;
    }

    private static JSONObject summary(JSONObject record) throws JSONException {
        JSONObject walk = record.getJSONObject("walking");
        return new JSONObject().put("route_id", record.getString("route_id"))
                .put("route_version", record.getString("route_version")).put("name", record.getString("name"))
                .put("created_at_unix_ms", record.getLong("created_at_unix_ms"))
                .put("distance_m", walk.getDouble("distance_m")).put("duration_s", walk.getDouble("duration_s"))
                .put("destination", record.getJSONArray("destination")).put("waypoints", record.getJSONArray("waypoints"));
    }

    private File root() throws IOException {
        File root = filesDir.getCanonicalFile();
        if (!root.isDirectory() && !root.mkdirs()) throw new IOException("Unable to create private route directory");
        return root;
    }

    private File indexFile() throws IOException {
        File file = new File(root(), "route_index.json");
        if (!file.getCanonicalFile().equals(file.getAbsoluteFile())) throw new IOException("Invalid route index path");
        return file;
    }

    private File recordFile(String id) throws IOException, JSONException {
        checkId(id);
        File directory = new File(root(), "routes");
        if (!directory.getCanonicalFile().equals(directory.getAbsoluteFile())) throw new IOException("Invalid routes directory");
        if (!directory.isDirectory() && !directory.mkdirs()) throw new IOException("Unable to create routes directory");
        File file = new File(directory, id + ".json");
        if (!file.getCanonicalFile().equals(file.getAbsoluteFile())) throw new IOException("Invalid route record path");
        return file;
    }

    private static void checkId(String id) throws JSONException {
        if (id == null || !id.matches("[A-Za-z0-9_-]{1,100}")) throw new JSONException("Invalid route identifier");
    }

    private static void atomicWrite(File target, String text) throws IOException, JSONException {
        byte[] bytes = bounded(text);
        File temp = File.createTempFile(".route-", ".tmp", target.getParentFile());
        try {
            temp.setReadable(false, false); temp.setWritable(false, false);
            temp.setReadable(true, true); temp.setWritable(true, true);
            FileOutputStream out = new FileOutputStream(temp);
            try { out.write(bytes); out.flush(); out.getFD().sync(); }
            finally { out.close(); }
            if (!temp.renameTo(target)) throw new IOException("Unable to replace saved route atomically");
        } finally { if (temp.exists()) temp.delete(); }
    }

    private static String readText(File file) throws IOException {
        if (!file.isFile() || file.length() > MAX_BYTES) throw new IOException("Invalid saved route size");
        FileInputStream in = new FileInputStream(file);
        try {
            ByteArrayOutputStream out = new ByteArrayOutputStream();
            byte[] buffer = new byte[8192]; int count;
            while ((count = in.read(buffer)) != -1) {
                if (out.size() + count > MAX_BYTES) throw new IOException("Saved route exceeds size limit");
                out.write(buffer, 0, count);
            }
            return out.toString("UTF-8");
        } finally { in.close(); }
    }

    private static byte[] bounded(String value) throws JSONException {
        try {
            if (value == null || value.length() > MAX_BYTES) throw new JSONException("Route exceeds size limit");
            byte[] bytes = value.getBytes("UTF-8");
            if (bytes.length > MAX_BYTES) throw new JSONException("Route exceeds size limit");
            return bytes;
        } catch (java.io.UnsupportedEncodingException e) { throw new JSONException("UTF-8 unavailable"); }
    }

    private static AmapClient.Point point(Object value) throws JSONException {
        try {
            if (value instanceof JSONArray) {
                JSONArray pair = (JSONArray) value;
                if (pair.length() != 2) throw new JSONException("Invalid coordinate pair");
                return new AmapClient.Point(number(pair.get(0), -180, 180), number(pair.get(1), -90, 90));
            }
            if (value instanceof JSONObject) {
                JSONObject point = (JSONObject) value;
                if (point.has("coordinate_system") && !"gcj02".equals(point.get("coordinate_system")))
                    throw new JSONException("Only GCJ02 coordinates are accepted");
                if (point.has("lng") && point.has("lat")) return new AmapClient.Point(number(point.get("lng"), -180, 180), number(point.get("lat"), -90, 90));
                if (point.has("lon") && point.has("lat")) return new AmapClient.Point(number(point.get("lon"), -180, 180), number(point.get("lat"), -90, 90));
                return new AmapClient.Point(number(point.get("longitude"), -180, 180), number(point.get("latitude"), -90, 90));
            }
        } catch (IllegalArgumentException e) { throw new JSONException("Invalid coordinate"); }
        throw new JSONException("Invalid coordinate");
    }

    private static JSONArray pair(AmapClient.Point point) throws JSONException {
        return new JSONArray().put(point.lon).put(point.lat);
    }

    private static String polyline(List<AmapClient.Point> points) {
        StringBuilder result = new StringBuilder();
        for (AmapClient.Point p : points) {
            if (result.length() > 0) result.append(';');
            result.append(Double.toString(p.lon)).append(',').append(Double.toString(p.lat));
        }
        return result.toString();
    }

    private static double number(Object value, double minimum) throws JSONException {
        return number(value, minimum, Double.MAX_VALUE);
    }

    private static double number(Object value, double minimum, double maximum) throws JSONException {
        if (!(value instanceof Number)) throw new JSONException("Numeric route field required");
        double result = ((Number) value).doubleValue();
        if (!RouteModel.finite(result) || result < minimum || result > maximum) throw new JSONException("Route number out of range");
        return result;
    }

    private static String text(JSONObject value, String key) throws JSONException {
        if (!value.has(key)) return "";
        Object text = value.get(key);
        if (!(text instanceof String)) throw new JSONException("Invalid walking instruction");
        return (String) text;
    }

    static Object actionValue(JSONObject object, String key) throws JSONException {
        if (!object.has(key)) return "";
        Object value = object.get(key);
        if (value instanceof String) return cleanText((String) value, 500);
        double code = number(value, 0);
        if (code != Math.rint(code) || code > Integer.MAX_VALUE) throw new JSONException("Invalid walking action code");
        return (int) code;
    }

    static String cleanText(String value, int max) throws JSONException {
        if (value == null || value.length() > max) throw new JSONException("Route text exceeds size limit");
        return value.replaceAll("[\\p{Cntrl}]", " ")
                .replaceAll("(?i)https?://\\S+", "[redacted URL]")
                .replaceAll("(?i)(?:api[_ -]?key|web_service_api_key|token|secret)\\s*[:=]\\s*\\S+", "[redacted credential]")
                .replaceAll("(?<![A-Za-z0-9])[a-fA-F0-9]{32}(?![A-Za-z0-9])", "[redacted token]");
    }

    private static void rejectPartial(JSONObject value) throws JSONException {
        if (value.has("ok") && !Boolean.TRUE.equals(value.get("ok"))) throw new JSONException("Partial route cannot be imported");
        if (value.has("errors") && !value.isNull("errors")) {
            Object errors = value.get("errors");
            boolean empty = errors instanceof JSONArray && ((JSONArray) errors).length() == 0
                    || errors instanceof JSONObject && ((JSONObject) errors).length() == 0
                    || errors instanceof String && ((String) errors).trim().isEmpty();
            if (!empty) throw new JSONException("Partial route cannot be imported");
        }
    }

    private static String canonical(Object value) throws JSONException {
        if (value == null || value == JSONObject.NULL) return "null";
        if (value instanceof JSONObject) {
            JSONObject object = (JSONObject) value;
            TreeSet<String> keys = new TreeSet<String>();
            Iterator<String> iterator = object.keys();
            while (iterator.hasNext()) keys.add(iterator.next());
            StringBuilder result = new StringBuilder("{");
            for (String key : keys) {
                if (result.length() > 1) result.append(',');
                result.append(JSONObject.quote(key)).append(':').append(canonical(object.get(key)));
            }
            return result.append('}').toString();
        }
        if (value instanceof JSONArray) {
            JSONArray array = (JSONArray) value;
            StringBuilder result = new StringBuilder("[");
            for (int i = 0; i < array.length(); i++) {
                if (i > 0) result.append(',');
                result.append(canonical(array.get(i)));
            }
            return result.append(']').toString();
        }
        if (value instanceof Number) {
            double number = ((Number) value).doubleValue();
            if (!RouteModel.finite(number)) throw new JSONException("Invalid route number");
            return BigDecimal.valueOf(number).stripTrailingZeros().toPlainString();
        }
        if (value instanceof Boolean) return value.toString();
        return JSONObject.quote(String.valueOf(value));
    }

    private static String hash(String value) throws JSONException {
        try {
            byte[] digest = MessageDigest.getInstance("SHA-256").digest(value.getBytes("UTF-8"));
            StringBuilder result = new StringBuilder();
            for (byte item : digest) result.append(String.format(java.util.Locale.US, "%02x", item & 255));
            return result.toString();
        } catch (Exception e) { throw new JSONException("Unable to version walking route"); }
    }
}
