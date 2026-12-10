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
                check(match.deviation(offsets[j], arcs[j], 3, ms) == WalkingRouteMatch.Deviation.ON_ROUTE);
                match.advance(0, arcs[j], 54.5, 0, 54.5, 3, ms);
            }
        }
        check(match.step == 0 && match.arc == 20.3);
        check(match.deviation(42, 0, 10, ms) == WalkingRouteMatch.Deviation.CHECKING);
        check(match.deviation(42, 0, 10, ms) == WalkingRouteMatch.Deviation.CHECKING);
        check(match.deviation(12, 0, 10, ms += 2000) == WalkingRouteMatch.Deviation.ON_ROUTE);
        check(match.deviation(35, 0, 10, ms += 2000) == WalkingRouteMatch.Deviation.CHECKING);
        check(match.deviation(41, 0, 10, ms += 3000) == WalkingRouteMatch.Deviation.CHECKING);
        check(match.deviation(47, 0, 10, ms += 3000) == WalkingRouteMatch.Deviation.OFF_ROUTE);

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
        check(match.deviation(2, 3, 8, ms += 3000) == WalkingRouteMatch.Deviation.OFF_ROUTE);
        check(!match.arrived(6, 4, 5, ms));
        check(!match.arrived(6, 4, 5, ms));
        check(!match.arrived(6, 30, 28, ms += 1000));
        check(!match.arrived(6, 4, 5, ms += 1000));
        check(match.arrived(6, 4, 5, ms += 1000));
    }
}
