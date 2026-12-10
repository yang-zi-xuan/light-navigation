package org.robotworkspace.phonegps;

public final class WalkingRouteMatchTest {
    private static void check(boolean condition) {
        if (!condition) throw new AssertionError();
    }
    public static void main(String[] args) {
        WalkingRouteMatch match = new WalkingRouteMatch();
        // Five archived outdoor planning origins projected back onto the first actual G1-11 route.
        // First turn is at arc 54.5 m. Only route-relative metres are needed to replay these fixes.
        double[] offsets = {8.2, 29.3, 17.6, 27.0, 9.6};
        double[] arcs = {0.8, 19.6, 0.0, 20.3, 0.0};
        long ms = 1000;
        for (int j = 0; j < offsets.length; j++) {
            // A persistent offset must not accumulate deviation evidence inside the corridor.
            for (int i = 0; i < 10; i++, ms += 2000) {
                WalkingRouteMatch.Deviation result = match.deviation(offsets[j], arcs[j], 3, ms);
                check(result != WalkingRouteMatch.Deviation.OFF_ROUTE);
                if (result == WalkingRouteMatch.Deviation.ON_ROUTE)
                    match.advance(0, arcs[j], 54.5, 0, 54.5, 3, ms);
            }
        }
        check(match.step == 0 && match.arc == 20.3);
        check(match.deviation(42, 0, 10, ms) == WalkingRouteMatch.Deviation.CHECKING);
        check(match.deviation(42, 0, 10, ms) == WalkingRouteMatch.Deviation.CHECKING);
        check(match.deviation(12, 0, 10, ms += 2000) == WalkingRouteMatch.Deviation.ON_ROUTE);
        check(match.deviation(35, 0, 10, ms += 2000) == WalkingRouteMatch.Deviation.CHECKING);
        check(match.deviation(41, 0, 10, ms += 3000) == WalkingRouteMatch.Deviation.CHECKING);
        check(match.deviation(47, 0, 10, ms += 3000) == WalkingRouteMatch.Deviation.CHECKING);
        check(match.deviation(49, 0, 10, ms += 3000) == WalkingRouteMatch.Deviation.OFF_ROUTE);

        // A fix on the outgoing leg must be reproducible. Then the actual turn remains latched.
        match.advance(0, 49, 50, 0, 50, 8, ms);
        match.advance(1, 68, 50, 50, 95, 8, ms += 2000);
        check(match.step == 0 && match.arc == 50);
        match.advance(0, 47, 50, 0, 50, 8, ms += 2000);
        match.advance(1, 52, 50, 50, 95, 8, ms += 2000);
        check(match.step == 0);
        match.advance(1, 55, 50, 50, 95, 8, ms += 2000);
        match.advance(1, 58, 50, 50, 95, 8, ms += 2000);
        check(match.step == 1 && match.arc == 58);
        match.advance(0, 49, 95, 0, 50, 8, ms += 2000);
        check(match.step == 1 && match.arc == 58);
        check(match.deviation(2, 5, 8, ms += 2000) == WalkingRouteMatch.Deviation.CHECKING);
        check(match.deviation(2, 4, 8, ms += 3000) == WalkingRouteMatch.Deviation.CHECKING);
        check(match.deviation(2, 3, 8, ms += 3000) == WalkingRouteMatch.Deviation.CHECKING);
        check(match.deviation(2, 0, 8, ms += 3000) == WalkingRouteMatch.Deviation.OFF_ROUTE);
        // A suspect fix between two readings of the outgoing leg breaks turn evidence.
        WalkingRouteMatch corner = new WalkingRouteMatch();
        corner.advance(0, 48, 50, 0, 50, 6, 1000);
        corner.advance(1, 56, 50, 50, 90, 6, 3000);
        check(corner.step == 0);
        check(corner.deviation(47, 60, 6, 5000) == WalkingRouteMatch.Deviation.CHECKING);
        check(corner.deviation(4, 57, 6, 7000) == WalkingRouteMatch.Deviation.ON_ROUTE);
        corner.advance(1, 57, 50, 50, 90, 6, 7000);
        check(corner.step == 0);
        corner.advance(1, 59, 50, 50, 90, 6, 9000);
        check(corner.step == 1);

        WalkingRouteMatch straight = new WalkingRouteMatch();
        straight.observeProvider("gps");
        straight.advance(0, 10, 110, 0, 110, 6, 1000);
        // A jump far ahead along the same straight step is sometimes followed by an
        // equally good fix at the original position. It must not latch arc or request a reroute.
        check(straight.deviation(1, 75, 6, 3000) == WalkingRouteMatch.Deviation.CHECKING);
        check(straight.arc == 10 && straight.step == 0);
        check(straight.deviation(3, 12, 6, 5000) == WalkingRouteMatch.Deviation.ON_ROUTE);
        straight.advance(0, 12, 110, 0, 110, 6, 5000);
        check(straight.arc == 12);
        // Correlated fixes from a new fallback provider start a separate evidence run.
        check(straight.deviation(44, 12, 6, 7000) == WalkingRouteMatch.Deviation.CHECKING);
        check(straight.deviation(44, 12, 6, 10000) == WalkingRouteMatch.Deviation.CHECKING);
        straight.observeProvider("network");
        check(straight.deviation(46, 12, 8, 13000) == WalkingRouteMatch.Deviation.CHECKING);
        check(straight.deviation(46, 12, 8, 16000) == WalkingRouteMatch.Deviation.CHECKING);
        check(straight.deviation(46, 12, 8, 19000) == WalkingRouteMatch.Deviation.CHECKING);
        check(straight.deviation(46, 12, 8, 22000) == WalkingRouteMatch.Deviation.OFF_ROUTE);
        check(WalkingRouteMatch.canHoldGuidance(7000, 2000));
        check(!WalkingRouteMatch.canHoldGuidance(7001, 2000));
        check(!WalkingRouteMatch.canHoldGuidance(1000, 2000));
        check(!WalkingRouteMatch.canHoldGuidance(1000, -1));

        check(!match.arrived(6, 4, 5, ms));
        check(!match.arrived(6, 4, 5, ms));
        check(!match.arrived(6, 30, 28, ms += 1000));
        check(!match.arrived(6, 4, 5, ms += 1000));
        check(match.arrived(6, 4, 5, ms += 1000));
    }
}
