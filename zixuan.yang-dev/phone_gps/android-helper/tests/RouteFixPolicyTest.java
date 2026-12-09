package org.robotworkspace.phonegps;

final class RouteFixPolicyTest {
    private static void check(boolean value) {
        if (!value) throw new AssertionError();
    }

    public static void main(String[] args) {
        long now = 60_000_000_000L, fresh = now - 1_000_000_000L;
        for (String source : new String[]{"gps", "network", "fused"}) {
            check(RouteFixPolicy.usable(source, fresh, now, 30, false, 31, 117));
            check(RouteFixPolicy.usable(source, now - 15_000_000_000L, now, 50, false, 31, 117));
            check(!RouteFixPolicy.usable(source, now - 15_000_000_001L, now, 30, false, 31, 117));
            check(!RouteFixPolicy.usable(source, now + 1, now, 5, false, 31, 117));
            check(!RouteFixPolicy.usable(source, 0, now, 5, false, 31, 117));
            check(!RouteFixPolicy.usable(source, fresh, now, 0, false, 31, 117));
            check(!RouteFixPolicy.usable(source, fresh, now, 51, false, 31, 117));
            check(!RouteFixPolicy.usable(source, fresh, now, Double.NaN, false, 31, 117));
            check(!RouteFixPolicy.usable(source, fresh, now, 10, true, 31, 117));
            check(!RouteFixPolicy.usable(source, fresh, now, 10, false, 100, 117));
            check(!RouteFixPolicy.usable(source, fresh, now, 10, false, 31, Double.NaN));
        }
        check(!RouteFixPolicy.usable("unknown", fresh, now, 10, false, 31, 117));
        check(RouteFixPolicy.prefer("gps", fresh, "network", now, now));
        check(!RouteFixPolicy.prefer("network", now, "gps", fresh, now));
        check(RouteFixPolicy.prefer("fused", now, "network", fresh, now));
        check(!RouteFixPolicy.prefer("network", fresh, "fused", now, now));
        check(RouteFixPolicy.prefer("network", fresh, null, 0, now));
        check(RouteFixPolicy.prefer("network", fresh, "gps", now - 6_000_000_000L, now));
    }
}
