package org.robotworkspace.phonegps;

import android.os.SystemClock;
import org.json.JSONArray;
import org.json.JSONObject;
import org.json.JSONTokener;
import java.io.ByteArrayOutputStream;
import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.IOException;
import java.security.MessageDigest;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.Comparator;
import java.util.Iterator;
import java.util.List;

/** Validated phone-only target commands, with durable bounded idempotency receipts. */
final class NavigationTargetCommand {
    static final int MAX_BYTES = 16 * 1024, MAX_RECENT = 32;
    private static final Object STORE_LOCK = new Object();

    static final class TargetPoint {
        final double longitude, latitude;
        final String name;
        TargetPoint(double longitude, double latitude, String name) {
            this.longitude = longitude == 0 ? 0 : longitude;
            this.latitude = latitude == 0 ? 0 : latitude;
            this.name = name;
        }
        JSONObject json() throws Exception {
            return new JSONObject().put("longitude", longitude).put("latitude", latitude)
                    .put("coordinate_system", "gcj02").put("name", name);
        }
        String canonical() {
            return "{\"longitude\":" + Double.toString(longitude) + ",\"latitude\":" + Double.toString(latitude)
                    + ",\"name\":" + JSONObject.quote(name) + "}";
        }
    }

    static final class Command {
        final String requestId, action, hash;
        final TargetPoint destination;
        final List<TargetPoint> waypoints;
        final boolean startNavigation;
        Command(String requestId, String action, TargetPoint destination, List<TargetPoint> waypoints,
                boolean startNavigation) throws Exception {
            this.requestId = requestId; this.action = action; this.destination = destination;
            this.waypoints = Collections.unmodifiableList(new ArrayList<TargetPoint>(waypoints));
            this.startNavigation = startNavigation;
            StringBuilder text = new StringBuilder("{\"schema_version\":1,\"action\":")
                    .append(JSONObject.quote(action)).append(",\"coordinate_system\":\"gcj02\",\"destination\":")
                    .append(destination == null ? "null" : destination.canonical()).append(",\"waypoints\":[");
            for (int i = 0; i < waypoints.size(); i++) { if (i > 0) text.append(','); text.append(waypoints.get(i).canonical()); }
            text.append("],\"start_navigation\":").append(startNavigation).append('}');
            hash = sha256(text.toString());
        }
        JSONArray waypointJson() throws Exception {
            JSONArray result = new JSONArray(); for (TargetPoint point : waypoints) result.put(point.json()); return result;
        }
    }

    interface Target {
        void apply(Command command) throws Exception;
        String navigationState();
        String sessionId();
    }

    static Command parse(String raw) throws Exception {
        if (raw == null || raw.length() > MAX_BYTES || raw.getBytes("UTF-8").length > MAX_BYTES) throw new IllegalArgumentException();
        boundedNesting(raw);
        JSONTokener tokener = new JSONTokener(raw);
        Object decoded = tokener.nextValue();
        if (!(decoded instanceof JSONObject) || tokener.nextClean() != 0) throw new IllegalArgumentException();
        JSONObject value = (JSONObject) decoded;
        fields(value, "schema_version", "request_id", "action", "coordinate_system", "destination", "waypoints", "start_navigation");
        Object version = value.opt("schema_version");
        if (!(version instanceof Number) || ((Number) version).doubleValue() != 1) throw new IllegalArgumentException();
        String request = string(value, "request_id");
        if (!safeId(request)) throw new IllegalArgumentException();
        String action = string(value, "action");
        if (!"set".equals(action) && !"clear".equals(action)) throw new IllegalArgumentException();
        if (!"gcj02".equals(string(value, "coordinate_system"))) throw new IllegalArgumentException();
        Object start = value.has("start_navigation") ? value.opt("start_navigation") : Boolean.FALSE;
        if (!(start instanceof Boolean)) throw new IllegalArgumentException();
        Object vias = value.has("waypoints") ? value.opt("waypoints") : new JSONArray();
        if (!(vias instanceof JSONArray) || ((JSONArray) vias).length() > 8) throw new IllegalArgumentException();
        List<TargetPoint> points = new ArrayList<TargetPoint>();
        for (int i = 0; i < ((JSONArray) vias).length(); i++) points.add(point(((JSONArray) vias).get(i)));
        TargetPoint destination = null;
        if ("set".equals(action)) destination = point(value.get("destination"));
        else if (!value.has("destination") || !value.isNull("destination") || !points.isEmpty() || (Boolean) start)
            throw new IllegalArgumentException();
        return new Command(request, action, destination, points, (Boolean) start);
    }

    private static TargetPoint point(Object raw) throws Exception {
        if (!(raw instanceof JSONObject)) throw new IllegalArgumentException();
        JSONObject value = (JSONObject) raw;
        fields(value, "longitude", "latitude", "name", "coordinate_system");
        Object longitude = value.opt("longitude"), latitude = value.opt("latitude");
        if (!(longitude instanceof Number) || !(latitude instanceof Number)) throw new IllegalArgumentException();
        double lon = ((Number) longitude).doubleValue(), lat = ((Number) latitude).doubleValue();
        if (Double.isNaN(lon) || Double.isInfinite(lon) || Double.isNaN(lat) || Double.isInfinite(lat)
                || lon < -180 || lon > 180 || lat < -90 || lat > 90) throw new IllegalArgumentException();
        if (value.has("coordinate_system") && !"gcj02".equals(string(value, "coordinate_system"))) throw new IllegalArgumentException();
        String name = value.has("name") ? string(value, "name") : "";
        if (name.length() > 256) throw new IllegalArgumentException();
        for (int i = 0; i < name.length(); i++) {
            char character = name.charAt(i);
            if (Character.isHighSurrogate(character)) {
                if (++i >= name.length() || !Character.isLowSurrogate(name.charAt(i))) throw new IllegalArgumentException();
            } else if (Character.isLowSurrogate(character)) throw new IllegalArgumentException();
        }
        return new TargetPoint(lon, lat, name.trim());
    }

    private static String string(JSONObject value, String key) throws Exception {
        Object item = value.get(key); if (!(item instanceof String)) throw new IllegalArgumentException(); return (String) item;
    }
    private static void fields(JSONObject value, String... allowed) {
        List<String> names = Arrays.asList(allowed); Iterator<String> keys = value.keys();
        while (keys.hasNext()) if (!names.contains(keys.next())) throw new IllegalArgumentException();
    }
    static boolean safeId(String value) { return value != null && value.matches("[A-Za-z0-9_-]{1,100}"); }

    private static void boundedNesting(String raw) {
        int depth = 0; boolean quoted = false, escaped = false;
        for (int i = 0; i < raw.length(); i++) {
            char character = raw.charAt(i);
            if (quoted) {
                if (escaped) escaped = false;
                else if (character == '\\') escaped = true;
                else if (character == '"') quoted = false;
            } else if (character == '"') quoted = true;
            else if (character == '[' || character == '{') { if (++depth > 16) throw new IllegalArgumentException(); }
            else if (character == ']' || character == '}') { if (--depth < 0) throw new IllegalArgumentException(); }
        }
        if (quoted || depth != 0) throw new IllegalArgumentException();
    }

    /** No caller-provided path, shell, URL, coordinates or exception text is logged. */
    static JSONObject execute(File files, String raw, Target target) {
        synchronized (STORE_LOCK) {
            Command command;
            try { command = parse(raw); }
            catch (Exception invalid) {
                // A syntactically invalid request may still have a safe ID for a rejection receipt.
                try {
                    if (raw == null || raw.length() > MAX_BYTES || raw.getBytes("UTF-8").length > MAX_BYTES) return null;
                    boundedNesting(raw);
                    JSONObject partial = new JSONObject(raw); Object id = partial.opt("request_id");
                    if (!(id instanceof String) || !safeId((String) id)) return null;
                    String action = "clear".equals(partial.opt("action")) ? "clear" : "set";
                    JSONObject rejected = base((String) id, sha256("invalid:" + raw), action, null, new JSONArray(), false,
                            false, "rejected", "invalid_payload", target);
                    return new Store(files).reject(rejected);
                } catch (Exception ignored) { return null; }
            }
            try { return new Store(files).execute(command, target); }
            catch (Exception unavailable) {
                // A missing/corrupt historical receipt is uncertain, never permission to reapply.
                try { return base(command.requestId, command.hash, command.action,
                        command.destination == null ? null : command.destination.json(), command.waypointJson(),
                        command.startNavigation, false, "unknown", "receipt_unavailable", target); }
                catch (Exception ignored) { return null; }
            }
        }
    }

    static final class Store {
        final File directory;
        Store(File files) throws IOException {
            directory = new File(files, "navigation_target_results");
            if ((!directory.mkdirs() && !directory.isDirectory()) || !directory.getCanonicalFile().getParentFile().equals(files.getCanonicalFile()))
                throw new IOException("Receipt storage unavailable");
        }
        JSONObject execute(Command command, Target target) throws Exception {
            File file = receipt(command.requestId);
            if (file.exists()) return previous(file, command.hash);
            JSONObject pending = base(command.requestId, command.hash, command.action, command.destination == null ? null : command.destination.json(),
                    command.waypointJson(), command.startNavigation, false, "unknown", "pending_application", target);
            try { write(file, pending); prune(command.requestId); }
            catch (Exception storageFailure) { return unknown(pending, "receipt_storage_failed"); }
            try { target.apply(command); }
            catch (Exception applicationFailure) {
                JSONObject uncertain = unknown(pending, "application_failed");
                try { write(file, uncertain); } catch (Exception ignored) { }
                return uncertain;
            }
            JSONObject accepted = base(command.requestId, command.hash, command.action, command.destination == null ? null : command.destination.json(),
                    command.waypointJson(), command.startNavigation, true, "accepted", null, target);
            try { write(file, accepted); return accepted; }
            catch (Exception storageFailure) { return unknown(pending, "receipt_storage_failed"); }
        }
        JSONObject reject(JSONObject rejected) throws Exception {
            File file = receipt(rejected.getString("request_id"));
            if (file.exists()) return previous(file, rejected.getString("request_hash"));
            try { write(file, rejected); prune(rejected.getString("request_id")); return rejected; }
            catch (Exception failure) { return unknown(rejected, "receipt_storage_failed"); }
        }
        private JSONObject previous(File file, String hash) throws Exception {
            JSONObject previous = read(file);
            fields(previous, "schema_version", "request_id", "request_hash", "action", "accepted", "status", "reason",
                    "destination", "waypoints", "coordinate_system", "start_requested", "navigation_state", "session_id",
                    "updated_at_unix_ms", "updated_elapsed_realtime_ms", "replayed");
            if (!file.getName().equals(string(previous, "request_id") + ".json")
                    || !string(previous, "request_hash").matches("[a-f0-9]{64}")
                    || !"gcj02".equals(string(previous, "coordinate_system"))
                    || !(previous.opt("accepted") instanceof Boolean) || !(previous.opt("start_requested") instanceof Boolean)
                    || !(previous.opt("replayed") instanceof Boolean)
                    || !string(previous, "status").matches("accepted|rejected|unknown")
                    || !string(previous, "action").matches("set|clear")) throw new IOException("Receipt unavailable");
            if (!hash.equals(previous.optString("request_hash", ""))) {
                JSONObject conflict = new JSONObject(previous.toString());
                return conflict.put("accepted", false).put("status", "request_conflict").put("reason", "request_id_conflict").put("replayed", true);
            }
            previous.put("replayed", true);
            try { write(file, previous); }
            catch (Exception failure) { return unknown(previous, "receipt_storage_failed"); }
            return previous;
        }
        private File receipt(String id) throws IOException {
            if (!safeId(id)) throw new IOException("Invalid receipt identity"); return new File(directory, id + ".json");
        }
        void write(File output, JSONObject value) throws Exception {
            File temp = new File(directory, output.getName() + ".tmp");
            FileOutputStream stream = new FileOutputStream(temp);
            try { stream.write(value.toString().getBytes("UTF-8")); stream.getFD().sync(); }
            finally { stream.close(); }
            if (!temp.renameTo(output)) { temp.delete(); throw new IOException("Receipt publish failed"); }
        }
        private void prune(final String keep) throws Exception {
            File[] files = directory.listFiles(); if (files == null) throw new IOException("Receipt storage unavailable");
            List<File> receipts = new ArrayList<File>();
            for (File file : files) if (file.isFile() && file.getName().endsWith(".json")
                    && safeId(file.getName().substring(0, file.getName().length() - 5))) receipts.add(file);
            Collections.sort(receipts, new Comparator<File>() { public int compare(File a, File b) {
                int time = Long.compare(a.lastModified(), b.lastModified()); return time == 0 ? a.getName().compareTo(b.getName()) : time;
            }});
            int remove = Math.max(0, receipts.size() - MAX_RECENT);
            for (File file : receipts) if (remove > 0 && !file.getName().equals(keep + ".json")) {
                if (!file.delete()) throw new IOException("Receipt cleanup failed"); remove--;
            }
        }
    }

    private static JSONObject base(String id, String hash, String action, JSONObject destination, JSONArray waypoints,
            boolean start, boolean accepted, String status, String reason, Target target) throws Exception {
        return new JSONObject().put("schema_version", 1).put("request_id", id).put("request_hash", hash).put("action", action)
                .put("accepted", accepted).put("status", status).put("reason", reason == null ? JSONObject.NULL : reason)
                .put("destination", destination == null ? JSONObject.NULL : destination).put("waypoints", waypoints)
                .put("coordinate_system", "gcj02").put("start_requested", start).put("navigation_state", target.navigationState())
                .put("session_id", target.sessionId()).put("updated_at_unix_ms", System.currentTimeMillis())
                .put("updated_elapsed_realtime_ms", SystemClock.elapsedRealtime()).put("replayed", false);
    }
    private static JSONObject unknown(JSONObject value, String reason) throws Exception {
        return new JSONObject(value.toString()).put("accepted", false).put("status", "unknown").put("reason", reason);
    }
    private static JSONObject read(File file) throws Exception {
        if (!file.isFile() || file.length() > 64 * 1024) throw new IOException("Receipt unavailable");
        FileInputStream input = new FileInputStream(file); ByteArrayOutputStream output = new ByteArrayOutputStream();
        try { byte[] buffer = new byte[4096]; int count;
            while ((count = input.read(buffer)) != -1) { if (output.size() + count > 64 * 1024) throw new IOException("Receipt unavailable"); output.write(buffer, 0, count); }
        } finally { input.close(); }
        String raw = new String(output.toByteArray(), "UTF-8");
        boundedNesting(raw);
        return new JSONObject(raw);
    }
    private static String sha256(String text) throws Exception {
        byte[] digest = MessageDigest.getInstance("SHA-256").digest(text.getBytes("UTF-8")); StringBuilder result = new StringBuilder();
        for (byte value : digest) { int n = value & 255; result.append("0123456789abcdef".charAt(n >>> 4)).append("0123456789abcdef".charAt(n & 15)); }
        return result.toString();
    }
}
