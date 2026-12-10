package org.robotworkspace.phonegps;

import org.json.JSONArray;
import org.json.JSONException;
import org.json.JSONObject;
import java.util.ArrayList;
import java.util.List;

/** Local geometric progress over a route actually returned by AMap. All points are GCJ02. */
final class RouteModel {
    static final class Step {
        final String instruction, road, action, assistant;
        final Object actionValue, assistantValue;
        final double distance, duration;
        final List<AmapClient.Point> points = new ArrayList<AmapClient.Point>();
        double start, end;

        Double departureBearing() {
            if (points.size() < 2) return null;
            AmapClient.Point first = points.get(0);
            for (int i = 1; i < points.size(); i++) {
                AmapClient.Point point = points.get(i);
                if (RouteModel.distance(first, point) >= 1.0)
                    return RouteApproach.bearing(first.lon, first.lat, point.lon, point.lat);
            }
            return null;
        }

        Step(JSONObject value) throws JSONException {
            instruction = RouteStore.cleanText(AmapClient.text(value, "instruction"), 2000);
            road = RouteStore.cleanText(AmapClient.text(value, "road"), 500);
            actionValue = RouteStore.actionValue(value, "action");
            assistantValue = RouteStore.actionValue(value, "assistant_action");
            action = String.valueOf(actionValue);
            assistant = String.valueOf(assistantValue);
            distance = value.has("distance") ? value.getDouble("distance") : -1;
            duration = value.has("duration") ? value.getDouble("duration") : -1;
            if (!finite(distance) || !finite(duration)
                    || (value.has("distance") && distance < 0) || (value.has("duration") && duration < 0))
                throw new JSONException("Invalid step distance/duration");
        }
    }
    static final class Segment {
        final AmapClient.Point a, b;
        final int step;
        final double start, length;
        Segment(AmapClient.Point a, AmapClient.Point b, int step, double start) {
            this.a = a; this.b = b; this.step = step; this.start = start;
            this.length = distance(a, b);
        }
    }
    static final class Progress {
        final int step;
        final double arc, offRoute, remaining, duration, nextTurn;
        final AmapClient.Point waypoint;
        Progress(int step, double arc, double offRoute, double remaining, double duration,
                 double nextTurn, AmapClient.Point waypoint) {
            this.step = step; this.arc = arc; this.offRoute = offRoute;
            this.remaining = remaining; this.duration = duration; this.nextTurn = nextTurn;
            this.waypoint = waypoint;
        }
    }

    final List<Step> steps = new ArrayList<Step>();
    final List<Segment> segments = new ArrayList<Segment>();
    final List<Double> waypointEnds = new ArrayList<Double>();
    double distance, duration, length;
    final WalkingRouteMatch match = new WalkingRouteMatch();

    RouteApproach approach;
    AmapClient.Point startPoint() { return steps.get(0).points.get(0); }


    static RouteModel parse(JSONObject result) throws JSONException {
        JSONObject path = result.getJSONObject("route").getJSONArray("paths").getJSONObject(0);
        RouteModel route = new RouteModel();
        route.distance = path.getDouble("distance");
        route.duration = path.getDouble("duration");
        if (!finite(route.distance) || !finite(route.duration) || route.distance < 0 || route.duration < 0)
            throw new JSONException("Invalid route distance/duration");
        JSONArray items = path.getJSONArray("steps");
        if (items.length() == 0 || items.length() > 5000) throw new JSONException("Missing steps");
        AmapClient.Point previous = null;
        int pointCount = 0;
        for (int i = 0; i < items.length(); i++) {
            JSONObject object = items.getJSONObject(i);
            Step step = new Step(object);
            step.start = route.length;
            String polyline = object.getString("polyline");
            if (polyline.length() > 8 * 1024 * 1024) throw new JSONException("Route too large");
            for (String pair : polyline.split(";", -1)) {
                if (++pointCount > 100000) throw new JSONException("Route too large");
                AmapClient.Point point = AmapClient.Point.parse(pair);
                step.points.add(point);
                if (previous != null) {
                    Segment segment = new Segment(previous, point, i, route.length);
                    if (segment.length > 0.001) {
                        route.segments.add(segment); route.length += segment.length;
                    }
                }
                previous = point;
                if (route.segments.size() > 100000) throw new JSONException("Route too large");
            }
            if (step.points.isEmpty()) throw new JSONException("Missing geometry");
            step.end = route.length;
            route.steps.add(step);
        }
        if (route.segments.isEmpty() || route.length <= 0) throw new JSONException("Missing geometry");
        JSONArray ends = path.optJSONArray("waypoint_ends");
        if (ends != null) {
            if (ends.length() > 8) throw new JSONException("Too many waypoint boundaries");
            double previousEnd = 0;
            for (int i = 0; i < ends.length(); i++) {
                double end = ends.getDouble(i);
                if (!finite(end) || end < previousEnd || end > route.length + 0.01)
                    throw new JSONException("Invalid waypoint boundary");
                route.waypointEnds.add(end); previousEnd = end;
            }
        }
        return route;
    }

    JSONObject toJson() throws JSONException {
        JSONArray items = new JSONArray();
        for (Step step : steps) {
            StringBuilder polyline = new StringBuilder();
            for (AmapClient.Point point : step.points) {
                if (polyline.length() > 0) polyline.append(';');
                // Double.toString preserves parsed geometry across save/load.
                polyline.append(Double.toString(point.lon)).append(',').append(Double.toString(point.lat));
            }
            items.put(new JSONObject().put("instruction", RouteStore.cleanText(step.instruction, 2000))
                    .put("road", RouteStore.cleanText(step.road, 500))
                    .put("action", step.actionValue).put("assistant_action", step.assistantValue)
                    .put("distance", step.distance >= 0 ? step.distance : step.end - step.start)
                    .put("duration", step.duration >= 0 ? step.duration : duration * (step.end - step.start) / length)
                    .put("polyline", polyline.toString()));
        }
        JSONArray ends = new JSONArray();
        for (Double end : waypointEnds) ends.put(end);
        JSONObject path = new JSONObject().put("distance", distance).put("duration", duration)
                .put("steps", items).put("waypoint_ends", ends);
        return new JSONObject().put("status", "1").put("route",
                new JSONObject().put("paths", new JSONArray().put(path)));
    }

    Progress locate(AmapClient.Point point) {
        double closest = Double.POSITIVE_INFINITY, arc = 0;
        Segment best = segments.get(0);
        // Prefer continuity at route crossings; a large jump triggers a replan instead of
        // silently jumping to a much later instruction on the same crossing.
        double minArc = Math.max(0, match.arc - 25), maxArc = match.arc + 120;
        for (Segment segment : segments) {
            if (segment.start + segment.length < minArc || segment.start > maxArc) continue;
            double cos = Math.cos(Math.toRadians(point.lat));
            double ax = Math.toRadians(segment.a.lon - point.lon) * 6371000 * cos;
            double ay = Math.toRadians(segment.a.lat - point.lat) * 6371000;
            double bx = Math.toRadians(segment.b.lon - point.lon) * 6371000 * cos;
            double by = Math.toRadians(segment.b.lat - point.lat) * 6371000;
            double dx = bx - ax, dy = by - ay;
            double denominator = dx * dx + dy * dy;
            double t = denominator == 0 ? 0 : Math.max(0, Math.min(1, -(ax * dx + ay * dy) / denominator));
            double off = Math.hypot(ax + t * dx, ay + t * dy);
            if (off < closest) { closest = off; arc = segment.start + t * segment.length; best = segment; }
        }
        double position = arc;
        int index = best.step;
        for (int i = 0; i < steps.size(); i++) {
            if (position <= steps.get(i).end || i == steps.size() - 1) { index = i; break; }
        }
        return progress(index, position, closest);
    }

    Progress advance(Progress projected, double accuracy, long fixMs) {
        Step candidate = steps.get(projected.step);
        match.advance(projected.step, projected.arc, steps.get(match.step).end,
                candidate.start, candidate.end, accuracy, fixMs);
        return progress(match.step, match.arc, projected.offRoute);
    }

    private Progress progress(int index, double position, double closest) {
        Step step = steps.get(index);
        double fraction = Math.max(0, Math.min(1, (length - position) / length));
        return new Progress(index, position, closest, distance * fraction, duration * fraction,
                Math.max(0, step.end - position), step.points.get(step.points.size() - 1));
    }

    static boolean finite(double value) { return !Double.isNaN(value) && !Double.isInfinite(value); }
    static double distance(AmapClient.Point a, AmapClient.Point b) {
        double lat = Math.toRadians(b.lat - a.lat), lon = Math.toRadians(b.lon - a.lon);
        double v = Math.sin(lat / 2) * Math.sin(lat / 2) + Math.cos(Math.toRadians(a.lat))
                * Math.cos(Math.toRadians(b.lat)) * Math.sin(lon / 2) * Math.sin(lon / 2);
        return 12742000 * Math.asin(Math.min(1, Math.sqrt(v)));
    }
}
