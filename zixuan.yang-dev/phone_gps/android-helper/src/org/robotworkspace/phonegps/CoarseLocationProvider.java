package org.robotworkspace.phonegps;

import android.content.Context;
import android.location.Location;

/** Replaceable WGS84 source. Local-coordinate providers need a calibrated adapter. */
interface CoarseLocationProvider {
    interface Factory { CoarseLocationProvider create(Context context); }
    String id();
    void start();
    void stop();
    Location latest(long nowMs, long maxAgeMs, double maxAccuracyM);
    String state();
}
