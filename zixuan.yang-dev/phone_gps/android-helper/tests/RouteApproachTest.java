package org.robotworkspace.phonegps;

public final class RouteApproachTest {
    private static void check(boolean value) {
        if (!value) throw new AssertionError();
    }

    public static void main(String[] args) {
        // The observed 40.58 m snap with 11.9 m accuracy exceeds the normal 25 m threshold.
        RouteApproach entry = RouteApproach.fromPlan(40.58, 40.58, 25);
        check(entry != null && entry.update(40.58, 270, 40.58, 25));
        check(entry.instruction().contains("向西方前进") && entry.instruction().contains("直线约41米"));
        check(entry.update(33, 317, 30, 25) && entry.distance == 33);
        check(entry.instruction().contains("向西北方前进"));
        // The fix can join a nearby point on the actual road before reaching its start.
        check(!entry.update(38, 310, 12, 25));
        check(RouteApproach.fromPlan(35, 18, 25) == null);
        check(RouteApproach.fromPlan(4, 4, 25) == null);

        entry = RouteApproach.fromPlan(67, 60, 25);
        check(entry.update(40, 90, 40, 25));
        check(!entry.update(70, 88, 55, 25)); // Walked away from the closest approach; replan.
        check(RouteApproach.bearing(0, 0, 0, 1) == 0);
        check(RouteApproach.bearing(0, 0, 1, 0) == 90);
        check(RouteApproach.bearing(0, 0, 0, -1) == 180);
        check(RouteApproach.bearing(0, 0, -1, 0) == 270);
    }
}
