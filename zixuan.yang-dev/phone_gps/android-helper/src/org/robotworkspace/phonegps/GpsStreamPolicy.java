package org.robotworkspace.phonegps;

/** Raw GPS validity is independent of map visibility and route guidance. */
final class GpsStreamPolicy {
    private static final long GPS_MAX_AGE_NANOS = 5_000_000_000L;
    private static final long NETWORK_MAX_AGE_NANOS = 30_000_000_000L;

    static String status(boolean permitted, boolean enabled, boolean listening,
            String provider, long unixMillis, long fixNanos, long nowNanos,
            double latitude, double longitude, boolean mock) {
        return statusForProvider("gps", permitted, enabled, listening, provider, unixMillis,
                fixNanos, nowNanos, latitude, longitude, mock);
    }

    static String statusForProvider(String expectedProvider, boolean permitted, boolean enabled, boolean listening,
            String provider, long unixMillis, long fixNanos, long nowNanos,
            double latitude, double longitude, boolean mock) {
        if (!permitted) return "permission_denied";
        if (!enabled) return "provider_disabled";
        if (!listening) return "request_failed";
        long maxAgeNanos = "network".equals(expectedProvider) ? NETWORK_MAX_AGE_NANOS : GPS_MAX_AGE_NANOS;
        if (!("gps".equals(expectedProvider) || "network".equals(expectedProvider))
                || !expectedProvider.equals(provider) || mock || unixMillis <= 0 || fixNanos <= 0
                || fixNanos > nowNanos || nowNanos - fixNanos > maxAgeNanos
                || Double.isNaN(latitude) || Double.isInfinite(latitude) || Math.abs(latitude) > 90
                || Double.isNaN(longitude) || Double.isInfinite(longitude) || Math.abs(longitude) > 180)
            return "no_fix";
        return "ok";
    }
}
