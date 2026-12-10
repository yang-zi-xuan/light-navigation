package org.robotworkspace.phonegps;

import java.util.Locale;

/** Live straight-line reference to the start of a road-snapped walking route. */
final class RouteApproach {
    private static final String[] DIRECTIONS = {"北", "东北", "东", "东南", "南", "西南", "西", "西北"};
    private double closest;
    private final WalkingRouteMatch.Evidence join = new WalkingRouteMatch.Evidence(2, 1000);
    private final WalkingRouteMatch.Evidence departure = new WalkingRouteMatch.Evidence(3, 6000);
    double distance, bearing;

    private RouteApproach(double gap) {
        closest = gap;
    }

    // Called only for a new route planned from an accepted phone location.
    static RouteApproach fromPlan(double gapToStart, double offsetFromRoute, double tolerance) {
        return offsetFromRoute > tolerance && gapToStart > tolerance ? new RouteApproach(gapToStart) : null;
    }

    // Once false, the route matcher takes over (or triggers a genuine replan).
    boolean update(double gapToStart, double bearingToStart, double offsetFromRoute, double tolerance,
                   double accuracy, long fixMs) {
        if (offsetFromRoute <= tolerance) {
            if (join.observe(1, fixMs)) return false;
        } else join.reset();
        if (gapToStart > closest + tolerance + WalkingRouteMatch.uncertaintyMargin(accuracy)) {
            if (departure.observe(1, fixMs)) return false;
        } else departure.reset();
        closest = Math.min(closest, gapToStart);
        distance = gapToStart;
        bearing = bearingToStart;
        return true;
    }

    static double bearing(double lon, double lat, double targetLon, double targetLat) {
        double a = Math.toRadians(lat), b = Math.toRadians(targetLat);
        double d = Math.toRadians(targetLon - lon);
        return (Math.toDegrees(Math.atan2(Math.sin(d) * Math.cos(b),
                Math.cos(a) * Math.sin(b) - Math.sin(a) * Math.cos(b) * Math.cos(d))) + 360) % 360;
    }

    String instruction() {
        String direction = DIRECTIONS[(int)Math.floor((bearing + 22.5) / 45.0) % 8];
        return String.format(Locale.CHINA, "沿现场可通行路径向%s方前进，接入高德步行路线起点（直线约%.0f米）",
                direction, distance);
    }
}
