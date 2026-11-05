package org.robotworkspace.phonegps;

import org.json.JSONArray;
import org.json.JSONException;
import org.json.JSONObject;
import java.io.ByteArrayOutputStream;
import java.io.InputStream;
import java.net.URL;
import java.net.URLEncoder;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import javax.net.ssl.HttpsURLConnection;

/** Only the documented Web Service v3 endpoints; no local coordinate approximation. */
class AmapClient {
    static final String CONVERT = "https://restapi.amap.com/v3/assistant/coordinate/convert";
    static final String WALKING = "https://restapi.amap.com/v3/direction/walking";
    static final String SEARCH = "https://restapi.amap.com/v3/place/text";

    static final class Failure extends Exception {
        final String code;
        Failure(String code, String message) { super(message); this.code = code; }
    }

    interface CancelCheck { boolean cancelled(); }

    static final class Point {
        final double lon, lat;
        Point(double lon, double lat) {
            if (Double.isNaN(lon) || Double.isInfinite(lon) || Math.abs(lon) > 180
                    || Double.isNaN(lat) || Double.isInfinite(lat) || Math.abs(lat) > 90)
                throw new IllegalArgumentException("Invalid coordinate");
            this.lon = lon; this.lat = lat;
        }
        String wire() { return String.format(Locale.US, "%.6f,%.6f", lon, lat); }
        JSONObject json(String system) throws JSONException {
            return new JSONObject().put("longitude", lon).put("latitude", lat)
                    .put("coordinate_system", system);
        }
        static Point parse(String text) {
            String[] pair = text.split(",", -1);
            if (pair.length != 2) throw new IllegalArgumentException("Invalid coordinate");
            return new Point(Double.parseDouble(pair[0]), Double.parseDouble(pair[1]));
        }
    }

    static final class Poi {
        final String name, address;
        final Point point;
        Poi(String name, String address, Point point) {
            this.name = name; this.address = address; this.point = point;
        }
    }

    Point convert(String key, Point gps) throws Failure {
        JSONObject result = get(CONVERT, key, "locations", gps.wire(), "coordsys", "gps");
        try { return Point.parse(result.getString("locations")); }
        catch (Exception e) { throw new Failure("invalid_conversion", "高德返回的转换坐标无效"); }
    }

    RouteModel walking(String key, Point origin, Point destination) throws Failure {
        JSONObject result = get(WALKING, key, "origin", origin.wire(),
                "destination", destination.wire());
        try { return RouteModel.parse(result); }
        catch (Exception e) { throw new Failure("invalid_route", "没有可用的步行路线或路线数据不完整"); }
    }

    RouteModel walkingVia(String key, Point origin, List<Point> waypoints, Point destination,
                          CancelCheck check) throws Failure {
        if (origin == null || destination == null || (waypoints != null && waypoints.size() > 8))
            throw new Failure("invalid_waypoints", "步行路线最多支持 8 个途经点");
        ArrayList<Point> targets = new ArrayList<Point>();
        if (waypoints != null) targets.addAll(waypoints);
        targets.add(destination);
        for (Point target : targets) if (target == null)
            throw new Failure("invalid_waypoints", "途经点坐标无效");
        ArrayList<RouteModel> completed = new ArrayList<RouteModel>();
        Point start = origin;
        for (Point target : targets) {
            checkCancelled(check);
            // Invoke the existing walking method: callers and offline tests can
            // supply a client implementation without a second network path.
            RouteModel leg = walking(key, start, target);
            checkCancelled(check);
            if (leg == null) throw new Failure("invalid_route", "步行路线分段不完整");
            completed.add(leg);
            start = target;
        }
        checkCancelled(check);
        try {
            JSONArray steps = new JSONArray();
            double distance = 0, duration = 0;
            ArrayList<Integer> boundarySteps = new ArrayList<Integer>();
            for (int i = 0; i < completed.size(); i++) {
                RouteModel leg = completed.get(i);
                JSONObject path = leg.toJson().getJSONObject("route").getJSONArray("paths").getJSONObject(0);
                JSONArray legSteps = path.getJSONArray("steps");
                for (int j = 0; j < legSteps.length(); j++) steps.put(legSteps.getJSONObject(j));
                distance += leg.distance; duration += leg.duration;
                if (i < completed.size() - 1) boundarySteps.add(steps.length() - 1);
            }
            JSONObject path = new JSONObject().put("distance", distance).put("duration", duration).put("steps", steps);
            RouteModel merged = RouteModel.parse(new JSONObject().put("route",
                    new JSONObject().put("paths", new JSONArray().put(path))));
            for (Integer index : boundarySteps) merged.waypointEnds.add(merged.steps.get(index).end);
            checkCancelled(check);
            return merged;
        } catch (Failure e) { throw e; }
        catch (Exception e) { throw new Failure("invalid_route", "步行路线分段合并失败，未替换现有路线"); }
    }

    private static void checkCancelled(CancelCheck check) throws Failure {
        if (Thread.currentThread().isInterrupted() || (check != null && check.cancelled()))
            throw new Failure("cancelled", "路线规划已取消");
    }

    List<Poi> search(String key, String keywords, String city) throws Failure {
        JSONObject result = get(SEARCH, key, "keywords", keywords, "city", city,
                "offset", "10", "page", "1", "extensions", "base");
        ArrayList<Poi> pois = new ArrayList<Poi>();
        JSONArray array = result.optJSONArray("pois");
        if (array != null) {
            for (int i = 0; i < array.length(); i++) {
                JSONObject item = array.optJSONObject(i);
                if (item == null) continue;
                try {
                    pois.add(new Poi(text(item, "name"), text(item, "address"),
                            Point.parse(item.getString("location"))));
                } catch (Exception ignored) { /* A POI without a coordinate cannot be selected. */ }
            }
        }
        return pois;
    }

    static String text(JSONObject object, String name) {
        Object value = object.opt(name);
        return value instanceof String ? (String) value : "";
    }

    private JSONObject get(String endpoint, String key, String... params) throws Failure {
        if (key == null || key.trim().isEmpty())
            throw new Failure("api_key_missing", "请先配置高德 Web Service API Key");
        HttpsURLConnection connection = null;
        try {
            StringBuilder query = new StringBuilder(endpoint).append("?output=JSON&key=")
                    .append(URLEncoder.encode(key, "UTF-8"));
            for (int i = 0; i < params.length; i += 2) {
                if (params[i + 1] == null || params[i + 1].isEmpty()) continue;
                query.append('&').append(params[i]).append('=')
                        .append(URLEncoder.encode(params[i + 1], "UTF-8"));
            }
            connection = (HttpsURLConnection) new URL(query.toString()).openConnection();
            connection.setInstanceFollowRedirects(false);
            connection.setConnectTimeout(8000);
            connection.setReadTimeout(10000);
            connection.setRequestMethod("GET");
            connection.setUseCaches(false);
            int status = connection.getResponseCode();
            if (status != 200) throw new Failure("http_" + status, "高德网络服务暂不可用（HTTP " + status + "）");
            ByteArrayOutputStream bytes = new ByteArrayOutputStream();
            InputStream input = connection.getInputStream();
            try {
                byte[] buffer = new byte[8192]; int count;
                while ((count = input.read(buffer)) != -1) {
                    if (bytes.size() + count > 4 * 1024 * 1024)
                        throw new Failure("response_too_large", "高德响应超出大小限制");
                    bytes.write(buffer, 0, count);
                }
            } finally { input.close(); }
            JSONObject result = new JSONObject(bytes.toString("UTF-8"));
            if (!"1".equals(result.optString("status"))) {
                String code = result.optString("infocode", "api_rejected");
                if (!code.matches("[A-Za-z0-9_]{1,40}")) code = "api_rejected";
                // Do not return raw body, info or exception messages, which can contain URLs/keys.
                throw new Failure(code, "高德拒绝请求，请检查 Key、服务权限和配额（" + code + "）");
            }
            return result;
        } catch (Failure e) { throw e; }
        catch (Exception e) { throw new Failure("network_error", "高德请求失败，请检查手机网络后重试"); }
        finally { if (connection != null) connection.disconnect(); }
    }
}
