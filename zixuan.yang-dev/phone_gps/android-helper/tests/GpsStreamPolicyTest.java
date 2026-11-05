package org.robotworkspace.phonegps;

public final class GpsStreamPolicyTest {
    private static int cases;
    private static void check(String expected, boolean allowed, boolean enabled, boolean listening,
            String provider, long unix, long stamp, long now, double lat, double lon, boolean mock) {
        String actual = GpsStreamPolicy.status(allowed, enabled, listening, provider, unix, stamp, now, lat, lon, mock);
        if (!expected.equals(actual)) throw new AssertionError(expected + " != " + actual);
        cases++;
    }
    public static void main(String[] args) {
        check("ok", true,true,true,"gps",1000,10_000_000_000L,11_000_000_000L,31,117,false);
        check("ok", true,true,true,"gps",1000,10_000_000_000L,15_000_000_000L,31,117,false);
        check("no_fix", true,true,true,"gps",1000,10_000_000_000L,15_000_000_001L,31,117,false);
        check("no_fix", true,true,true,null,0,0,15_000_000_000L,Double.NaN,Double.NaN,false);
        check("no_fix", true,true,true,"network",1000,10_000_000_000L,11_000_000_000L,31,117,false);
        check("no_fix", true,true,true,"gps",1000,10_000_000_000L,11_000_000_000L,31,117,true);
        check("no_fix", true,true,true,"gps",0,10_000_000_000L,11_000_000_000L,31,117,false);
        check("no_fix", true,true,true,"gps",1000,12_000_000_000L,11_000_000_000L,31,117,false);
        check("no_fix", true,true,true,"gps",1000,10_000_000_000L,11_000_000_000L,Double.NaN,117,false);
        check("no_fix", true,true,true,"gps",1000,10_000_000_000L,11_000_000_000L,31,Double.POSITIVE_INFINITY,false);
        check("no_fix", true,true,true,"gps",1000,10_000_000_000L,11_000_000_000L,91,117,false);
        check("no_fix", true,true,true,"gps",1000,10_000_000_000L,11_000_000_000L,31,181,false);
        check("permission_denied", false,true,true,"gps",1000,10_000_000_000L,11_000_000_000L,31,117,false);
        check("provider_disabled", true,false,true,"gps",1000,10_000_000_000L,11_000_000_000L,31,117,false);
        check("request_failed", true,true,false,"gps",1000,10_000_000_000L,11_000_000_000L,31,117,false);
        if (!"ok".equals(GpsStreamPolicy.statusForProvider("network", true,true,true,"network",1000,
                10_000_000_000L,20_000_000_000L,31,117,false))) throw new AssertionError("valid network");
        cases++;
        if (!"no_fix".equals(GpsStreamPolicy.statusForProvider("network", true,true,true,"gps",1000,
                10_000_000_000L,11_000_000_000L,31,117,false))) throw new AssertionError("network must not adopt GPS");
        cases++;
        if (!"no_fix".equals(GpsStreamPolicy.statusForProvider("network", true,true,true,"network",1000,
                10_000_000_000L,40_000_000_001L,31,117,false))) throw new AssertionError("stale network");
        cases++;
        if (!"no_fix".equals(GpsStreamPolicy.statusForProvider("other", true,true,true,"other",1000,
                10_000_000_000L,11_000_000_000L,31,117,false))) throw new AssertionError("unknown provider");
        cases++;
        System.out.println(cases + " GPS/location validity cases passed");
    }
}
