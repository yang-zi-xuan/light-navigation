package org.robotworkspace.phonegps;

public final class RouteApproachTest {
    private static void check(boolean value) {
        if (!value) throw new AssertionError();
    }

    public static void main(String[] args) {
        // The observed 40.58 m snap with 11.9 m accuracy exceeds the normal 25 m threshold.
        RouteApproach entry = RouteApproach.fromPlan(40.58, 40.58, 25);
        check(entry != null && entry.update(40.58, 270, 40.58, 25, 10, 1000));
        check(entry.instruction().contains("向西方前进") && entry.instruction().contains("直线约41米"));
        check(entry.update(33, 317, 30, 25, 10, 3000) && entry.distance == 33);
        check(entry.instruction().contains("向西北方前进"));
        // The fix can join a nearby point on the actual road before reaching its start.
        check(entry.update(38, 310, 12, 25, 10, 4000));
        check(entry.update(38, 310, 12, 25, 10, 4000)); // two reads of one fix
        check(!entry.update(35, 310, 11, 25, 10, 6000));
        check(RouteApproach.fromPlan(35, 18, 25) == null);
        check(RouteApproach.fromPlan(4, 4, 25) == null);

        entry = RouteApproach.fromPlan(67, 60, 25);
        check(entry.update(40, 90, 40, 25, 10, 1000));
        check(entry.update(72, 88, 55, 25, 10, 3000));
        check(entry.update(75, 87, 59, 25, 10, 6000));
        check(!entry.update(80, 85, 64, 25, 10, 10000)); // Walked away from the closest approach; replan.
        check(RouteApproach.bearing(0, 0, 0, 1) == 0);
        check(RouteApproach.bearing(0, 0, 1, 0) == 90);
        check(RouteApproach.bearing(0, 0, 0, -1) == 180);
        check(RouteApproach.bearing(0, 0, -1, 0) == 270);
    }
}
