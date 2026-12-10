package org.robotworkspace.phonegps;

/** Clockwise bearing of the rear optical axis in Android's east/north/up frame. */
final class RearCameraHeading {
    static double magneticDegrees(float[] rotation) {
        // Android +Z comes out of the display; the rear lens points along device -Z.
        double east = -rotation[2], north = -rotation[5];
        // Near vertical, a projected optical axis gives an indeterminate heading.
        if (Math.hypot(east, north) < 0.20) return Double.NaN;
        return normalize(Math.toDegrees(Math.atan2(east, north)));
    }

    static double normalize(double degrees) {
        double positive = degrees % 360.0;
        return positive < 0 ? positive + 360.0 : positive;
    }
}
