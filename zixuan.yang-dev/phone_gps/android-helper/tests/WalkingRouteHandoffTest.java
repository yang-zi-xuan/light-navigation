package org.robotworkspace.phonegps;

import static org.robotworkspace.phonegps.WalkingRouteHandoff.Decision.*;

public final class WalkingRouteHandoffTest {
    static void check(boolean value) { if (!value) throw new AssertionError(); }

    public static void main(String[] args) {
        // The five saved outdoor planning origins projected onto the actual west (A) and south (B) routes.
        // Each pair is [distance to polyline, along-route arc], in metres.
        double[][] old = {{8.2,0.8},{29.3,19.6},{17.6,0},{27,20.3},{9.6,0}};
        double[][] offered = {{20.1,24.2},{2.2,0},{27.4,16.6},{0.8,1.9},{27,26.2}};
        WalkingRouteHandoff h = new WalkingRouteHandoff(1000, old[0][1], offered[0][1], 0);
        long t = 1000;
        for (int i = 1; i < old.length; i++) {
            check(h.compare(t += 3000, 8, 20.3, old[i][1], old[i][0],
                    offered[i][1], offered[i][0], 24, Double.NaN) == WAIT);
        }
        check(h.compare(t += 3000, 8, 20.3, 0, 9.6, 26.2, 27, 24, Double.NaN) == WAIT);
        check(h.compare(t += 3000, 8, 20.3, 0, 9.6, 26.2, 27, 24, Double.NaN) == KEEP);

        h = new WalkingRouteHandoff(1000, 60, 0, 0);
        check(h.compare(1000, 8, 62, 60, 45, 0, 3, 2, Double.NaN) == WAIT);
        check(h.compare(2000, 8, 62, 60, 45, 2, 3, 2, Double.NaN) == WAIT);
        check(h.compare(2000, 8, 62, 60, 46, 3, 4, 4, Double.NaN) == WAIT);
        check(h.compare(4500, 8, 62, 60, 48, 5, 2, 5, Double.NaN) == WAIT);
        check(h.compare(8100, 8, 62, 60, 51, 9, 3, 9, Double.NaN) == WAIT);
        check(h.compare(11500, 8, 62, 60, 53, 12, 3, 12, Double.NaN) == SWITCH);

        // Reversing on the same physical road: offsets alone cannot choose a direction.
        h = new WalkingRouteHandoff(1000, 55, 0, 0);
        check(h.compare(3000, 6, 100, 54, 2, 1, 2, 1, Double.NaN) == WAIT);
        check(h.compare(7000, 6, 100, 47, 2, 8, 3, 8, Double.NaN) == WAIT);
        check(h.compare(10000, 6, 100, 45, 2, 10, 2, 10, Double.NaN) == WAIT);
        check(h.compare(13000, 6, 100, 40, 2, 15, 2, 15, Double.NaN) == WAIT);
        check(h.compare(16000, 6, 100, 37, 2, 19, 2, 19, Double.NaN) == SWITCH);

        // At a fork the fix can drift towards the parallel candidate while stationary.
        // Modest lateral gain needs measurable progress along the new geometry.
        h = new WalkingRouteHandoff(0, 20, 0, 0);
        h.observeProvider("gps");
        for (int i = 1; i <= 5; i++)
            check(h.compare(i * 3000L, 8, 20, 20, 34, 2, 15, 2, Double.NaN) == WAIT);
        check(h.compare(18000, 8, 20, 20, 36, 10, 14, 12, Double.NaN) == WAIT);
        h.observeProvider("network");
        check(h.compare(21000, 8, 20, 20, 37, 14, 13, 14, Double.NaN) == WAIT);
        check(h.compare(24000, 8, 20, 20, 40, 17, 12, 17, Double.NaN) == WAIT);
        check(h.compare(27000, 8, 20, 20, 42, 20, 12, 20, Double.NaN) == WAIT);
        check(h.compare(30000, 8, 20, 20, 44, 23, 12, 23, Double.NaN) == SWITCH);

        // Both too far away, including a snapped route start: no false first step.
        h = new WalkingRouteHandoff(0, 20, 0, 0);
        for (int i = 1; i < 9; i++)
            check(h.compare(i * 3000, 8, 20, 20, 75, 0, 42, 8, Double.NaN) == WAIT);
        // Genuine approach eventually puts consecutive fixes on the candidate.
        check(h.compare(29000, 8, 20, 20, 65, 0, 16, 25, Double.NaN) == WAIT);
        check(h.compare(32000, 8, 20, 20, 65, 2, 10, 26, Double.NaN) == WAIT);
        check(h.compare(35000, 8, 20, 20, 65, 5, 6, 29, Double.NaN) == WAIT);
        check(h.compare(39000, 8, 20, 20, 65, 9, 6, 33, Double.NaN) == WAIT);
        check(h.compare(42000, 8, 20, 20, 65, 12, 5, 36, Double.NaN) == WAIT);
        check(h.compare(45000, 8, 20, 20, 65, 15, 4, 39, Double.NaN) == SWITCH);

        // A verified 40 m snap: the user can start the connector while stationary at the
        // plan origin, then follow the approach instruction until the road itself is reached.
        h = new WalkingRouteHandoff(0, 20, 0, 40);
        check(h.compare(3000, 10, 20, 20, 100, 0, 39, 1, 39) == WAIT);
        check(h.compare(6000, 10, 20, 20, 101, 0, 38, 2, 38) == WAIT);
        check(h.compare(9000, 10, 20, 20, 99, 0, 41, 1, 41) == WAIT);
        check(h.compare(12000, 10, 20, 20, 98, 0, 40, 1, 40) == SWITCH);
        h = new WalkingRouteHandoff(0, 20, 0, 40);
        for (int i = 1; i <= 5; i++)
            check(h.compare(i * 3000, 10, 20, 20, 48, 0, 40, 1, 40) == WAIT);
        h = new WalkingRouteHandoff(0, 20, 0, 80);
        for (int i = 1; i <= 5; i++)
            check(h.compare(i * 3000, 8, 20, 20, 100, 0, 77, 25, 77) == WAIT); // outside connector
        // Stayed away from both AND walked away from the planning origin. Ask for new geometry.
        h = new WalkingRouteHandoff(0, 20, 0, 0);
        check(h.compare(3000, 10, 20, 20, 70, 0, 47, 45, Double.NaN) == WAIT);
        check(h.compare(6000, 10, 20, 20, 71, 0, 49, 48, Double.NaN) == WAIT);
        check(h.compare(9000, 10, 20, 20, 73, 0, 52, 52, Double.NaN) == REPLAN);
    }
}
