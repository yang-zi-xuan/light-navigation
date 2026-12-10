package org.robotworkspace.phonegps;

import android.location.Location;
import android.location.LocationListener;
import android.location.LocationManager;
import android.os.Bundle;
import android.os.Looper;
import android.os.SystemClock;
import java.util.HashMap;
import java.util.HashSet;

/** Active walking routes own their fallback subscriptions. The raw GPS stream has its own listener. */
final class RouteLocationSource implements LocationListener {
    private static final String[] PROVIDERS = {LocationManager.GPS_PROVIDER, "fused", LocationManager.NETWORK_PROVIDER};
    private final LocationManager manager;
    private final HashSet<String> subscribed = new HashSet<>();
    private final HashMap<String, Location> fixes = new HashMap<>();

    RouteLocationSource(LocationManager manager) { this.manager = manager; }

    static boolean usable(Location fix, long nowNs) {
        return fix != null && fix.hasAccuracy() && RouteFixPolicy.usable(fix.getProvider(), fix.getElapsedRealtimeNanos(),
                nowNs, fix.getAccuracy(), fix.isFromMockProvider(), fix.getLatitude(), fix.getLongitude());
    }

    @Override public void onLocationChanged(Location fix) {
        if (!usable(fix, SystemClock.elapsedRealtimeNanos())) return;
        Location previous = fixes.get(fix.getProvider());
        if (previous == null || fix.getElapsedRealtimeNanos() > previous.getElapsedRealtimeNanos())
            fixes.put(fix.getProvider(), new Location(fix));
    }
    @Override public void onStatusChanged(String provider, int status, Bundle extras) { }
    @Override public void onProviderEnabled(String provider) { }
    @Override public void onProviderDisabled(String provider) { fixes.remove(provider); }

    Location current(Location gps) {
        if (manager == null) return null;
        onLocationChanged(gps);
        Location best = null;
        for (String provider : PROVIDERS) {
            try {
                if (!manager.isProviderEnabled(provider)) { fixes.remove(provider); continue; }
                if (!LocationManager.GPS_PROVIDER.equals(provider) && !subscribed.contains(provider)) {
                    manager.requestLocationUpdates(provider, 1000L, 0f, this, Looper.getMainLooper());
                    subscribed.add(provider);
                }
                // Retain Android's elapsed-realtime stamp even for cached or batched fixes.
                Location known = manager.getLastKnownLocation(provider);
                if (known != null && provider.equals(known.getProvider())) onLocationChanged(known);
                Location fix = fixes.get(provider);
                long now = SystemClock.elapsedRealtimeNanos();
                if (usable(fix, now) && RouteFixPolicy.prefer(provider,
                        fix.getElapsedRealtimeNanos(), fix.getAccuracy(), best == null ? null : best.getProvider(),
                        best == null ? 0 : best.getElapsedRealtimeNanos(), best == null ? 0 : best.getAccuracy(), now)) best = fix;
            } catch (IllegalArgumentException | SecurityException unavailable) {
                fixes.remove(provider);
            }
        }
        return best;
    }

    void stop() {
        if (manager != null && !subscribed.isEmpty()) {
            try { manager.removeUpdates(this); } catch (SecurityException ignored) { }
        }
        subscribed.clear();
        fixes.clear();
    }
}
