package org.robotworkspace.phonegps;

/** All walking-route sources use the same physical fix, accuracy and clock requirements. */
final class RouteFixPolicy {
    static final long MAX_AGE_MS = 15000;
    static final float MAX_ACCURACY_M = 50;

    static boolean usable(String provider, long fixNs, long nowNs, double accuracy, boolean mock,
                          double latitude, double longitude) {
        return ("gps".equals(provider) || "network".equals(provider) || "fused".equals(provider))
                && !mock && fixNs > 0 && fixNs <= nowNs && nowNs - fixNs <= MAX_AGE_MS * 1000000L
                && accuracy > 0 && accuracy <= MAX_ACCURACY_M
                && latitude >= -90 && latitude <= 90 && longitude >= -180 && longitude <= 180;
    }

    static boolean prefer(String candidate, long candidateNs, String current, long currentNs, long nowNs) {
        if (current == null) return true;
        // A fresh fallback must not be hidden behind a GPS sample already too old at the G1 bridge.
        boolean freshCandidate = nowNs - candidateNs <= GpsStreamPolicy.GPS_MAX_AGE_NANOS;
        boolean freshCurrent = nowNs - currentNs <= GpsStreamPolicy.GPS_MAX_AGE_NANOS;
        if (freshCandidate != freshCurrent) return freshCandidate;
        if ("gps".equals(current) != "gps".equals(candidate)) return "gps".equals(candidate);
        return candidateNs > currentNs;
    }
}
