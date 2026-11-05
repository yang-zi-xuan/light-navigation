package org.robotworkspace.phonegps;

import android.content.Context;
import org.json.JSONObject;
import java.io.File;
import java.io.FileOutputStream;
import java.util.List;
import java.util.concurrent.atomic.AtomicBoolean;

/** Explicit, read-only service check; results never become navigation or GPS. */
final class MapApiCheck {
    private static final AtomicBoolean RUNNING = new AtomicBoolean();

    static void run(Context context, final AmapClient api, final String identity) {
        if (!RUNNING.compareAndSet(false, true)) return;
        final File target = new File(context.getFilesDir(), "map_api_check.json");
        new Thread(new Runnable() {
            @Override public void run() {
                try {
                    JSONObject result = new JSONObject().put("provider", "amap_jsapi")
                            .put("started_at_unix_ms", System.currentTimeMillis())
                            .put("status", "running").put("navigation_started", false);
                    write(target, result);
                    boolean conversion = false, walking = false, search = false;
                    try {
                        // Public landmark coordinates are test inputs, never phone GPS.
                        AmapClient.Point mapped = api.convert(identity, new AmapClient.Point(116.391, 39.907));
                        conversion = mapped != null;
                        result.put("coordinate_conversion", conversion);
                    } catch (AmapClient.Failure failure) { result.put("conversion_error", safeCode(failure)); }
                    write(target, result);
                    try {
                        RouteModel route = api.walking(identity, new AmapClient.Point(116.4271, 39.903),
                                new AmapClient.Point(116.4284, 39.9032));
                        walking = route != null && !route.segments.isEmpty();
                        result.put("walking", walking).put("distance_m", route.distance)
                                .put("duration_s", route.duration).put("step_count", route.steps.size());
                        // A public-landmark sample for explicit map preview tests;
                        // it is not adopted or added to the user's route history.
                        write(new File(target.getParentFile(), "map_api_route.json"), route.toJson());
                    } catch (AmapClient.Failure failure) { result.put("walking_error", safeCode(failure)); }
                    write(target, result);
                    try {
                        List<AmapClient.Poi> places = api.search(identity, "北京站", "北京");
                        search = places != null && !places.isEmpty();
                        result.put("place_search", search).put("search_result_count", places.size());
                    } catch (AmapClient.Failure failure) { result.put("search_error", safeCode(failure)); }
                    result.put("status", "complete").put("ok", conversion && walking && search)
                            .put("completed_at_unix_ms", System.currentTimeMillis());
                    write(target, result);
                } catch (Exception failure) {
                    try { write(target, new JSONObject().put("status", "error").put("ok", false)
                            .put("error_code", "service_check_failed").put("navigation_started", false)); }
                    catch (Exception ignored) { }
                } finally { RUNNING.set(false); }
            }
        }, "map-readonly-check").start();
    }

    private static String safeCode(AmapClient.Failure failure) {
        String code = failure.code;
        return code != null && code.matches("[A-Za-z_][A-Za-z0-9_]{0,39}")
                && !code.matches("[a-fA-F0-9]{32,64}") ? code : "api_request_failed";
    }

    private static void write(File target, JSONObject value) throws Exception {
        File temp = new File(target.getParentFile(), "map_api_check.json.tmp");
        FileOutputStream output = new FileOutputStream(temp);
        try { output.write(value.toString().getBytes("UTF-8")); output.flush(); output.getFD().sync(); }
        finally { output.close(); }
        if (!temp.renameTo(target)) throw new java.io.IOException("Unable to save service check");
    }
}
