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
        check(RouteFixPolicy.prefer("gps", fresh, 12, "network", now, 12, now));
        check(!RouteFixPolicy.prefer("network", now, 12, "gps", fresh, 12, now));
        check(RouteFixPolicy.prefer("fused", now, 8, "gps", fresh, 45, now));
        check(!RouteFixPolicy.prefer("gps", now, 45, "fused", fresh, 8, now));
        check(!RouteFixPolicy.prefer("network", now, 36, "gps", fresh, 12, now));
        check(RouteFixPolicy.prefer("network", fresh, 30, null, 0, 0, now));
        check(RouteFixPolicy.prefer("network", fresh, 36, "gps", now - 6_000_000_000L, 8, now));
    }
}
