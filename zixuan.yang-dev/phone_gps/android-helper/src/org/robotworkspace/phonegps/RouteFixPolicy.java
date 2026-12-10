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

    // Compare fixes in the same freshness window in meters. Age accounts for motion
    // since acquisition. Similar quality favors GNSS over a provider switch.
    private static double uncertainty(String provider, double accuracy, long stamp, long now) {
        double ageSeconds = (now - stamp) / 1e9;
        double tieAllowance = "gps".equals(provider) ? 0 : "fused".equals(provider) ? 2 : 3;
        return accuracy + ageSeconds + tieAllowance;
    }

    static boolean prefer(String candidate, long candidateNs, double candidateAccuracy,
                          String current, long currentNs, double currentAccuracy, long nowNs) {
        if (current == null) return true;
        boolean freshCandidate = nowNs - candidateNs <= GpsStreamPolicy.GPS_MAX_AGE_NANOS;
        boolean freshCurrent = nowNs - currentNs <= GpsStreamPolicy.GPS_MAX_AGE_NANOS;
        if (freshCandidate != freshCurrent) return freshCandidate;
        double next = uncertainty(candidate, candidateAccuracy, candidateNs, nowNs);
        double selected = uncertainty(current, currentAccuracy, currentNs, nowNs);
        return next < selected || (next == selected && candidateNs > currentNs);
    }
}
