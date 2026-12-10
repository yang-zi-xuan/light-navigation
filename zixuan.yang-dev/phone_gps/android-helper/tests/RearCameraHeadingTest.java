package org.robotworkspace.phonegps;

public final class RearCameraHeadingTest {
    private static double projected(double heading, double pitch) {
        double az = Math.toRadians(heading), el = Math.toRadians(pitch);
        // Device +Y points left on the robot; +X points up at zero pitch.
        float[] r = {(float)(-Math.sin(az) * Math.sin(el)), (float)-Math.cos(az), (float)(-Math.sin(az) * Math.cos(el)),
                     (float)(-Math.cos(az) * Math.sin(el)), (float)Math.sin(az), (float)(-Math.cos(az) * Math.cos(el)),
                     (float)Math.cos(el), 0f, (float)-Math.sin(el)};
        return RearCameraHeading.magneticDegrees(r);
    }
    public static void main(String[] args) {
        for (double a : new double[]{0, 45, 90, 180, 270, 315, 359}) {
            for (double pitch : new double[]{-30, 0, 30}) {
                if (Math.abs(projected(a, pitch) - a) > .001) throw new AssertionError("mount axes");
            }
        }
        if (!Double.isNaN(projected(90, 90))) throw new AssertionError("vertical lens");
        if (RearCameraHeading.normalize(355 + 10) != 5) throw new AssertionError("east declination");
        if (RearCameraHeading.normalize(5 - 10) != 355) throw new AssertionError("west declination");
    }
}
