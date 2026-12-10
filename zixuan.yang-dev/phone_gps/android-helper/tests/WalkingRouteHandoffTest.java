package org.robotworkspace.phonegps;

import static org.robotworkspace.phonegps.WalkingRouteHandoff.Decision.*;

public final class WalkingRouteHandoffTest {
    static void check(boolean value) { if (!value) throw new AssertionError(); }

    public static void main(String[] args) {
        // The five saved outdoor planning origins projected onto the actual west (A) and south (B) routes.
        // Each pair is [distance to polyline, along-route arc], in metres.
        double[][] old = {{8.2,0.8},{29.3,19.6},{17.6,0},{27,20.3},{9.6,0}};
        double[][] offered = {{20.1,24.2},{2.2,0},{27.4,16.6},{0.8,1.9},{27,26.2}};
        WalkingRouteHandoff h = new WalkingRouteHandoff(1000, old[0][1], offered[0][1]);
        long t = 1000;
        for (int i = 1; i < old.length; i++) {
            check(h.compare(t += 3000, 8, 20.3, old[i][1], old[i][0],
                    offered[i][1], offered[i][0], 24) == WAIT);
        }
        check(h.compare(t += 3000, 8, 20.3, 0, 9.6, 26.2, 27, 24) == WAIT);
        check(h.compare(t += 3000, 8, 20.3, 0, 9.6, 26.2, 27, 24) == KEEP);

        h = new WalkingRouteHandoff(1000, 60, 0);
        check(h.compare(1000, 8, 62, 60, 45, 0, 3, 2) == WAIT);
        check(h.compare(2000, 8, 62, 60, 45, 2, 3, 2) == WAIT);
        check(h.compare(2000, 8, 62, 60, 46, 3, 4, 4) == WAIT);
        check(h.compare(4500, 8, 62, 60, 48, 5, 2, 5) == WAIT);
        check(h.compare(8100, 8, 62, 60, 51, 9, 3, 9) == SWITCH);

        // Reversing on the same physical road: offsets alone cannot choose a direction.
        h = new WalkingRouteHandoff(1000, 55, 0);
        check(h.compare(3000, 6, 100, 54, 2, 1, 2, 1) == WAIT);
        check(h.compare(7000, 6, 100, 47, 2, 8, 3, 8) == WAIT);
        check(h.compare(10000, 6, 100, 45, 2, 10, 2, 10) == WAIT);
        check(h.compare(13000, 6, 100, 40, 2, 15, 2, 15) == SWITCH);

        // Both too far away, including a snapped route start: no false first step.
        h = new WalkingRouteHandoff(0, 20, 0);
        for (int i = 1; i < 9; i++)
            check(h.compare(i * 3000, 8, 20, 20, 75, 0, 42, 8) == WAIT);
        // Genuine approach eventually puts consecutive fixes on the candidate.
        check(h.compare(29000, 8, 20, 20, 65, 0, 16, 25) == WAIT);
        check(h.compare(32000, 8, 20, 20, 65, 2, 10, 26) == WAIT);
        check(h.compare(35000, 8, 20, 20, 65, 5, 6, 29) == SWITCH);

        // Stayed away from both AND walked away from the planning origin. Ask for new geometry.
        h = new WalkingRouteHandoff(0, 20, 0);
        check(h.compare(3000, 10, 20, 20, 70, 0, 47, 45) == WAIT);
        check(h.compare(6000, 10, 20, 20, 71, 0, 49, 48) == WAIT);
        check(h.compare(9000, 10, 20, 20, 73, 0, 52, 52) == REPLAN);
    }
}
