package org.robotworkspace.phonegps;

import android.content.Context;
import android.app.Activity;
import android.graphics.Color;
import android.graphics.Bitmap;
import android.graphics.Rect;
import android.net.Uri;
import android.net.http.SslError;
import android.os.Handler;
import android.os.Build;
import android.os.Looper;
import android.os.SystemClock;
import android.util.Base64;
import android.view.Gravity;
import android.view.MotionEvent;
import android.view.View;
import android.view.PixelCopy;
import android.view.ViewTreeObserver;
import android.view.Window;
import android.webkit.ConsoleMessage;
import android.webkit.GeolocationPermissions;
import android.webkit.JavascriptInterface;
import android.webkit.JsResult;
import android.webkit.PermissionRequest;
import android.webkit.SslErrorHandler;
import android.webkit.WebChromeClient;
import android.webkit.WebResourceError;
import android.webkit.WebResourceRequest;
import android.webkit.WebResourceResponse;
import android.webkit.WebSettings;
import android.webkit.WebView;
import android.webkit.WebViewClient;
import android.widget.FrameLayout;
import android.widget.TextView;
import org.json.JSONArray;
import org.json.JSONException;
import org.json.JSONObject;
import java.io.ByteArrayInputStream;
import java.io.ByteArrayOutputStream;
import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.security.MessageDigest;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.UUID;
import java.util.concurrent.CountDownLatch;
import java.util.concurrent.Executor;
import java.util.concurrent.TimeUnit;

/** A bounded JS request/response bridge; no native files, GPS or navigation controls are exposed to JS. */
final class PhoneMapView extends FrameLayout {
    private static final String ORIGIN = "https://phone-navigation.invalid/";
    private static final int MAX_REPLY_BYTES = 8 * 1024 * 1024;
    private static final long REQUEST_TIMEOUT_MS = 25000;
    private final Handler main = new Handler(Looper.getMainLooper());
    private final Object lock = new Object();
    private final Map<String, Pending> pending = new HashMap<String, Pending>();
    private final WebView web;
    private final TextView status;
    private final File configFile, statusFile;
    private volatile boolean configured, destroyed;
    private volatile String identity = "";
    private boolean configurationLoaded, pageLoaded, apiReady, mapReady, pageFailed;
    private long generation;
    private String webKey = "", securityCode = "", lastStatus = "";
    private JSONObject lastRender;
    private JSONObject lastCoarseRender;
    private RouteModel renderedRoute;
    private long lastCaptureMs;
    private boolean capturePending;
    private long captureAttempt;
    private volatile long snapshotGeneration;
    private volatile long renderRevision;
    private long routeRenderGeneration;
    private String snapshotIdentity = "";
    private JSONObject viewportSnapshot;
    private Runnable viewportPublisher;

    private static final class Pending {
        final String id = UUID.randomUUID().toString();
        final long generation;
        final String operation;
        final JSONObject payload;
        final CountDownLatch done = new CountDownLatch(1);
        volatile JSONObject result;
        volatile String error;
        Pending(long generation, String operation, JSONObject payload) {
            this.generation = generation; this.operation = operation; this.payload = payload;
        }
        void fail(String code) { error = code; done.countDown(); }
    }

    PhoneMapView(Context context) {
        super(context);
        configFile = new File(context.getFilesDir(), "amap_web_config.json");
        statusFile = new File(context.getFilesDir(), "map_status.json");
        WebView.setWebContentsDebuggingEnabled(false);
        web = new WebView(context);
        WebSettings settings = web.getSettings();
        settings.setJavaScriptEnabled(true);
        settings.setAllowFileAccess(false); settings.setAllowContentAccess(false);
        settings.setAllowFileAccessFromFileURLs(false); settings.setAllowUniversalAccessFromFileURLs(false);
        settings.setMixedContentMode(WebSettings.MIXED_CONTENT_NEVER_ALLOW);
        settings.setGeolocationEnabled(false); settings.setDomStorageEnabled(true);
        settings.setJavaScriptCanOpenWindowsAutomatically(false); settings.setSupportMultipleWindows(false);
        settings.setCacheMode(WebSettings.LOAD_NO_CACHE);
        web.setSaveEnabled(false); web.setSaveFromParentEnabled(false);
        web.setOnTouchListener(new View.OnTouchListener() {
            @Override public boolean onTouch(View view, MotionEvent event) {
                int action = event.getActionMasked();
                if (view.getParent() != null) {
                    if (action == MotionEvent.ACTION_UP || action == MotionEvent.ACTION_CANCEL)
                        view.getParent().requestDisallowInterceptTouchEvent(false);
                    else if (action == MotionEvent.ACTION_DOWN || action == MotionEvent.ACTION_MOVE
                            || action == MotionEvent.ACTION_POINTER_DOWN || action == MotionEvent.ACTION_POINTER_UP)
                        view.getParent().requestDisallowInterceptTouchEvent(true);
                }
                return false;
            }
        });
        web.addJavascriptInterface(new ResponseBridge(), "PhoneMapBridge");
        web.setWebChromeClient(new WebChromeClient() {
            @Override public boolean onConsoleMessage(ConsoleMessage message) { return true; }
            @Override public void onPermissionRequest(PermissionRequest request) { request.deny(); }
            @Override public void onGeolocationPermissionsShowPrompt(String origin, GeolocationPermissions.Callback callback) {
                callback.invoke(origin, false, false);
            }
            @Override public boolean onJsAlert(WebView v, String url, String message, JsResult result) { result.cancel(); return true; }
            @Override public boolean onJsConfirm(WebView v, String url, String message, JsResult result) { result.cancel(); return true; }
        });
        web.setWebViewClient(new WebViewClient() {
            @Override public boolean shouldOverrideUrlLoading(WebView v, String url) { return true; }
            public boolean shouldOverrideUrlLoading(WebView v, WebResourceRequest request) { return true; }
            @Override public WebResourceResponse shouldInterceptRequest(WebView v, WebResourceRequest request) {
                return allowedResource(request.getUrl().toString()) ? null : blocked();
            }
            @Override public WebResourceResponse shouldInterceptRequest(WebView v, String url) {
                return allowedResource(url) ? null : blocked();
            }
            @Override public void onReceivedSslError(WebView v, SslErrorHandler handler, SslError error) {
                handler.cancel(); failPage("ssl_error");
            }
            @Override public void onReceivedError(WebView v, WebResourceRequest request, WebResourceError error) {
                if (request.isForMainFrame()) failPage("sdk_unavailable");
            }
            @Override public void onPageFinished(WebView v, String url) {
                if (destroyed || !ORIGIN.equals(url) || pageLoaded) return;
                pageLoaded = true;
                if (!configured) return;
                initializePage();
            }
        });
        addView(web, new LayoutParams(LayoutParams.MATCH_PARENT, LayoutParams.MATCH_PARENT));
        status = new TextView(context); status.setTextColor(Color.rgb(28, 45, 56));
        status.setBackgroundColor(0xeeffffff); status.setPadding(12, 6, 12, 6); status.setTextSize(12);
        LayoutParams label = new LayoutParams(LayoutParams.MATCH_PARENT, LayoutParams.WRAP_CONTENT, Gravity.TOP);
        addView(status, label);
        reloadConfig();
    }

    boolean hasConfiguration() { return configured && !destroyed; }
    String configurationIdentity() { return hasConfiguration() ? identity : ""; }
    boolean snapshotReady() { return configured && apiReady && mapReady && !pageFailed && !destroyed; }
    boolean snapshotCaptureSupported() { return Build.VERSION.SDK_INT >= 26; }
    boolean snapshotVisible() {
        return isShown() && getWindowVisibility() == View.VISIBLE && getGlobalVisibleRect(new Rect());
    }
    long snapshotMapGeneration() { return generation; }
    long snapshotRouteGeneration() { return routeRenderGeneration; }

    void configure(String key, String security) throws IOException, JSONException {
        key = key == null ? "" : key.trim(); security = security == null ? "" : security.trim();
        if (!validCredential(key) || !validCredential(security)) throw new JSONException("Invalid Web JS configuration");
        JSONObject value = new JSONObject().put("web_api_key", key).put("security_js_code", security);
        atomicWrite(configFile, value.toString());
        reloadConfig();
    }

    void reloadConfig() {
        if (Looper.myLooper() != Looper.getMainLooper()) { main.post(new Runnable() { public void run() { reloadConfig(); } }); return; }
        if (destroyed) return;
        String key = "", security = "", nextIdentity = "";
        try {
            JSONObject value = new JSONObject(read(configFile, 4096));
            Object a = value.opt("web_api_key"), b = value.opt("security_js_code");
            if (a instanceof String && b instanceof String && validCredential((String) a) && validCredential((String) b)) {
                key = (String) a; security = (String) b;
                nextIdentity = digest(key + "\n" + security);
            }
        } catch (Exception ignored) { /* No credential or raw file content is logged. */ }
        if (configurationLoaded && nextIdentity.equals(identity) && !pageFailed) return;
        configurationLoaded = true;
        cancelAll("config_changed");
        synchronized (lock) { generation++; }
        configured = !nextIdentity.isEmpty(); identity = nextIdentity; webKey = key; securityCode = security;
        snapshotGeneration++;
        viewportSnapshot = null;
        pageLoaded = false; apiReady = false; mapReady = false; pageFailed = false;
        web.stopLoading(); web.clearCache(true); web.clearHistory();
        setStatus(configured ? "loading" : "missing_key", configured ? "" : "api_key_missing");
        try {
            InputStream input = getContext().getAssets().open("phone-map.html");
            String html;
            try { html = read(input, 256 * 1024); } finally { input.close(); }
            web.loadDataWithBaseURL(ORIGIN, html, "text/html", "UTF-8", null);
        } catch (Exception ignored) { failPage("asset_missing"); }
    }

    JSONObject request(String operation, JSONObject payload) throws AmapClient.Failure {
        if (Looper.myLooper() == Looper.getMainLooper()) throw failure("main_thread");
        if (!operation.equals("convert") && !operation.equals("walking") && !operation.equals("search")
                && !operation.equals("viewport")) throw failure("invalid_request");
        final Pending item;
        synchronized (lock) {
            if (destroyed) throw failure("destroyed");
            if (!configured) throw failure("api_key_missing");
            if (pending.size() >= 32) throw failure("busy");
            item = new Pending(generation, operation, payload);
            pending.put(item.id, item);
        }
        main.post(new Runnable() { public void run() { dispatch(item); } });
        try {
            if (!item.done.await(REQUEST_TIMEOUT_MS, TimeUnit.MILLISECONDS)) {
                synchronized (lock) { if (pending.get(item.id) == item) pending.remove(item.id); }
                cancelJavaScript(item.id, item.generation);
                throw failure("timeout");
            }
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
            synchronized (lock) { if (pending.get(item.id) == item) pending.remove(item.id); }
            cancelJavaScript(item.id, item.generation);
            throw failure("cancelled");
        }
        if (item.error != null) throw failure(item.error);
        synchronized (lock) { if (destroyed || item.generation != generation) throw failure("config_changed"); }
        if (item.result == null) throw failure("invalid_response");
        return item.result;
    }

    private void initializePage() {
        final Pending init, map;
        synchronized (lock) {
            init = new Pending(generation, "_initialize", null);
            map = new Pending(generation, "_map", null);
            pending.put(init.id, init); pending.put(map.id, map);
        }
        try {
            JSONObject config = new JSONObject().put("key", webKey).put("security", securityCode)
                    .put("generation", init.generation).put("init_id", init.id).put("map_id", map.id);
            evaluate("window.PhoneMap&&window.PhoneMap.initialize(" + config.toString() + ");");
            ArrayList<Pending> queued;
            synchronized (lock) { queued = new ArrayList<Pending>(pending.values()); }
            for (Pending item : queued) if (!item.operation.startsWith("_")) dispatch(item);
            main.postDelayed(new Runnable() { public void run() {
                synchronized (lock) {
                    if (destroyed || init.generation != generation) return;
                    if (!apiReady) { failPage("sdk_unavailable"); return; }
                    if (!mapReady) {
                        pending.remove(map.id); setStatus("error", "map_timeout");
                    }
                }
            } }, 20000);
        } catch (Exception ignored) { failPage("sdk_unavailable"); }
    }

    private void dispatch(Pending item) {
        synchronized (lock) {
            if (destroyed || item.generation != generation || pending.get(item.id) != item) return;
        }
        if (!pageLoaded) return;
        try {
            JSONObject request = new JSONObject().put("id", item.id).put("generation", item.generation)
                    .put("operation", item.operation).put("payload", item.payload);
            evaluate("window.PhoneMap&&window.PhoneMap.request(" + request.toString() + ");");
        } catch (Exception ignored) { finishFailure(item, "invalid_request"); }
    }

    public final class ResponseBridge {
        @JavascriptInterface public void viewportChanged() {
            main.post(new Runnable() { public void run() {
                if (destroyed) return;
                viewportSnapshot = null; invalidateViewport();
                if (viewportPublisher != null) viewportPublisher.run();
            } });
        }
        @JavascriptInterface public void receiveResponse(String id, String json) {
            final Pending item;
            synchronized (lock) {
                item = pending.get(id);
                if (item == null || destroyed || item.generation != generation) return;
            }
            try {
                if (json == null || json.length() > MAX_REPLY_BYTES || json.getBytes("UTF-8").length > MAX_REPLY_BYTES)
                    throw new JSONException("Reply too large");
                JSONObject value = new JSONObject(json);
                Object replyGeneration = value.opt("generation");
                if (!(replyGeneration instanceof Number) || ((Number) replyGeneration).doubleValue() != item.generation) return;
                Object ok = value.opt("ok");
                if (!(ok instanceof Boolean)) throw new JSONException("Invalid reply");
                JSONObject data = Boolean.TRUE.equals(ok) ? value.getJSONObject("data") : null;
                if (Boolean.TRUE.equals(ok) && (item.operation.equals("_initialize") && !Boolean.TRUE.equals(data.opt("api_ready"))
                        || item.operation.equals("_map") && !Boolean.TRUE.equals(data.opt("map_ready"))))
                    throw new JSONException("Invalid readiness acknowledgement");
                String error = Boolean.TRUE.equals(ok) ? null : controlledCode(value.optString("error"));
                synchronized (lock) {
                    if (pending.get(id) != item || item.generation != generation || destroyed) return;
                    pending.remove(id); item.result = data; item.error = error;
                    if (item.operation.startsWith("_")) {
                        final long replyPage = item.generation;
                        main.post(new Runnable() { public void run() {
                            if (destroyed || replyPage != generation) return;
                            if (item.error != null) {
                                if (item.operation.equals("_initialize")) failPage(item.error);
                                else setStatus("error", item.error);
                            } else {
                                if (item.operation.equals("_initialize")) apiReady = true;
                                if (item.operation.equals("_map")) mapReady = true;
                                setStatus(apiReady && mapReady ? "ready" : "loading", "");
                                if (lastRender != null) render(lastRender);
                                if (lastCoarseRender != null) renderCoarse(lastCoarseRender);
                            }
                        } });
                    }
                    item.done.countDown();
                }
            } catch (Exception ignored) { finishFailure(item, "invalid_response"); }
        }
    }

    Object snapshotViewport() { return viewportSnapshot == null ? JSONObject.NULL : viewportSnapshot; }

    private void invalidateViewport() {
        snapshotGeneration++; renderRevision++; captureAttempt++; capturePending = false; lastCaptureMs = 0;
    }

    /** UI-only operation on a dedicated worker; GPS/planning workers keep running. */
    void setViewport(String raw, final Executor executor, final Runnable publish) {
        final JSONObject command;
        try { command = MapViewportCommand.parse(raw); }
        catch (Exception invalid) { return; }
        final String id = command.optString("request_id");
        if (viewportSnapshot != null && id.equals(viewportSnapshot.optString("request_id"))) {
            publish.run(); return; // Never re-anchor a replay to a newer position.
        }
        viewportPublisher = publish;
        try { viewportSnapshot = new JSONObject(command.toString()).put("status", "applying"); }
        catch (JSONException impossible) { return; }
        invalidateViewport(); publish.run();
        executor.execute(new Runnable() { public void run() {
            JSONObject result;
            try { result = request("viewport", command).put("status", "applied"); }
            catch (Exception error) {
                try { result = new JSONObject(command.toString()).put("status", "error")
                        .put("error", error instanceof AmapClient.Failure ? ((AmapClient.Failure) error).code : "invalid_response"); }
                catch (JSONException impossible) { return; }
            }
            final JSONObject applied = result;
            main.post(new Runnable() { public void run() {
                if (destroyed || viewportSnapshot == null || !id.equals(viewportSnapshot.optString("request_id"))) return;
                viewportSnapshot = applied; invalidateViewport(); publish.run();
            } });
        } });
    }

    void update(RouteModel route, AmapClient.Point current, AmapClient.Point destination,
                List<AmapClient.Point> waypoints, boolean preview, AmapClient.Point planningOrigin,
                android.location.Location currentFix) {
        if (destroyed) return;
        renderRevision++;
        try {
            boolean changed = route != renderedRoute || lastRender == null;
            if (changed) routeRenderGeneration++;
            JSONArray points = changed ? new JSONArray() : lastRender.getJSONArray("route");
            if (changed && route != null) for (RouteModel.Step step : route.steps)
                for (AmapClient.Point point : step.points) points.put(pair(point));
            JSONArray via = new JSONArray();
            if (waypoints != null) for (AmapClient.Point point : waypoints) via.put(pair(point));
            JSONObject value = new JSONObject().put("generation", generation).put("route", points)
                    .put("current", current == null ? JSONObject.NULL : pair(current))
                    .put("planning_origin", route == null || planningOrigin == null ? JSONObject.NULL : pair(planningOrigin))
                    .put("current_accuracy_m", current == null || currentFix == null || !currentFix.hasAccuracy()
                            ? JSONObject.NULL : currentFix.getAccuracy())
                    .put("current_provider", current == null || currentFix == null ? JSONObject.NULL : currentFix.getProvider())
                    .put("destination", destination == null ? JSONObject.NULL : pair(destination))
                    .put("waypoints", via).put("preview", preview);
            lastRender = value; renderedRoute = route;
            JSONObject delta = new JSONObject().put("generation", generation).put("current", value.get("current"))
                    .put("destination", value.get("destination")).put("waypoints", via).put("preview", preview)
                    .put("planning_origin", value.get("planning_origin")).put("current_provider", value.get("current_provider"))
                    .put("current_accuracy_m", value.get("current_accuracy_m")).put("route_changed", changed);
            if (changed) delta.put("route", points);
            render(delta);
        } catch (Exception ignored) { /* Invalid geometry cannot affect navigation state. */ }
    }

    private void render(JSONObject value) {
        if (!destroyed && pageLoaded) {
            try {
                value.put("generation", generation);
                evaluate("window.PhoneMap&&window.PhoneMap.update(" + value.toString() + ");");
            } catch (JSONException ignored) { }
        }
    }

    /** Coarse context has its own display channel; it never becomes current/route. */
    void updateCoarse(JSONObject source) {
        if (destroyed) return;
        renderRevision++;
        JSONObject value = new JSONObject();
        try {
            value.put("generation", generation).put("enabled", source != null && Boolean.TRUE.equals(source.opt("enabled")))
                    .put("usable_for_visual_context", false).put("point", JSONObject.NULL)
                    .put("reference_only", true).put("navigable", false)
                    .put("target_reference", JSONObject.NULL);
            String state = source == null ? "error" : source.optString("state", "error");
            if (!state.matches("ready|disabled|waiting_location|poor_accuracy|stale_location|permission_denied|provider_unavailable|unsupported_provider|error")) state = "error";
            String provider = source == null ? "unknown" : source.optString("provider_id", "unknown");
            if (!provider.matches("[A-Za-z0-9_-]{1,64}")) provider = "unknown";
            value.put("state", state).put("provider_id", provider);
            JSONObject raw = source == null ? null : source.optJSONObject("location");
            JSONObject mapped = source == null ? null : source.optJSONObject("map_location");
            JSONObject limits = source == null ? null : source.optJSONObject("limits");
            Double accuracy = coarseNumber(raw, "accuracy_m"), rawAge = coarseNumber(raw, "age_ms"), mapAge = coarseNumber(mapped, "age_ms");
            Double updated = coarseMillis(source, "updated_elapsed_realtime_ms");
            Double rawFix = coarseMillis(raw, "fix_elapsed_realtime_ms");
            Double mapSourceFix = coarseMillis(mapped, "source_fix_elapsed_realtime_ms");
            boolean sameFix = updated != null && rawFix != null && mapSourceFix != null
                    && rawFix.doubleValue() == mapSourceFix.doubleValue() && rawAge != null && mapAge != null
                    && Math.abs(updated - rawAge - rawFix) <= 2 && Math.abs(updated - mapAge - mapSourceFix) <= 2;
            Double maxAge = coarseNumber(limits, "max_location_age_ms"), maxAccuracy = coarseNumber(limits, "max_accuracy_m");
            double ageLimit = maxAge == null || maxAge <= 0 ? 30000 : Math.min(30000, maxAge);
            double accuracyLimit = maxAccuracy == null || maxAccuracy <= 0 ? 200 : Math.min(200, maxAccuracy);
            value.put("max_age_ms", ageLimit);
            boolean usable = source != null && Boolean.TRUE.equals(source.opt("enabled"))
                    && Boolean.TRUE.equals(source.opt("reference_only")) && Boolean.FALSE.equals(source.opt("navigable"))
                    && Boolean.TRUE.equals(source.opt("usable_for_visual_context")) && "ready".equals(state)
                    && raw != null && mapped != null && "wgs84".equals(raw.optString("coordinate_system"))
                    && "gcj02".equals(mapped.optString("coordinate_system")) && Boolean.FALSE.equals(raw.opt("is_mock"))
                    && accuracy != null && accuracy > 0 && accuracy <= accuracyLimit
                    && sameFix && rawAge <= ageLimit && mapAge <= ageLimit;
            Double lon = coarseCoordinate(mapped, "longitude"), lat = coarseCoordinate(mapped, "latitude");
            usable = usable && lon != null && lat != null && Math.abs(lon) <= 180 && Math.abs(lat) <= 90;
            if (usable) {
                value.put("usable_for_visual_context", true).put("point", pair(new AmapClient.Point(lon, lat)))
                        .put("accuracy_m", accuracy).put("age_ms", Math.max(rawAge, mapAge));
                JSONObject reference = source.optJSONObject("target_reference");
                Double distance = coarseNumber(reference, "distance_m"), bearing = coarseNumber(reference, "geographic_bearing_deg");
                if (distance != null) {
                    JSONObject clean = new JSONObject().put("distance_m", distance).put("bearing_reliable", false);
                    String direction = reference.optString("geographic_direction", "");
                    Double ratio = coarseNumber(limits, "bearing_min_distance_accuracy_ratio");
                    double minimumRatio = ratio == null ? 3 : Math.max(3, ratio);
                    if (Boolean.TRUE.equals(reference.opt("bearing_reliable")) && bearing != null && bearing < 360
                            && direction.matches("N|NE|E|SE|S|SW|W|NW") && distance >= accuracy * minimumRatio)
                        clean.put("bearing_reliable", true).put("geographic_bearing_deg", bearing).put("geographic_direction", direction);
                    value.put("target_reference", clean);
                }
            }
        } catch (Exception invalid) {
            try { value.put("usable_for_visual_context", false).put("point", JSONObject.NULL).put("target_reference", JSONObject.NULL); }
            catch (JSONException ignored) { }
        }
        lastCoarseRender = value; renderCoarse(value);
    }

    private static Double coarseCoordinate(JSONObject value, String name) {
        Object number = value == null ? null : value.opt(name);
        if (!(number instanceof Number)) return null;
        double result = ((Number) number).doubleValue();
        return RouteModel.finite(result) ? result : null;
    }

    private static Double coarseNumber(JSONObject value, String name) {
        Double result = coarseCoordinate(value, name);
        return result != null && result >= 0 ? result : null;
    }

    private static Double coarseMillis(JSONObject value, String name) {
        Double result = coarseNumber(value, name);
        // Keep identities exactly representable when checking the JSON number pair.
        return result != null && result <= 9007199254740991d && result == Math.rint(result) ? result : null;
    }

    private void renderCoarse(JSONObject value) {
        if (!destroyed && pageLoaded) {
            try {
                value.put("generation", generation);
                evaluate("window.PhoneMap&&window.PhoneMap.updateCoarse(" + value.toString() + ");");
            } catch (JSONException ignored) { }
        }
    }

    /** Export the visible navigation panel and its map, never settings or system bars. */
    void publishSnapshot(final JSONObject navigation, final Executor writer) {
        final File destination = new File(getContext().getFilesDir(), "navigation_map.json");
        String identity = navigation.optString("session_id") + ":" + navigation.optString("target_request_id")
                + ":" + navigation.optString("route_id") + ":" + navigation.optString("route_version")
                + ":" + navigation.optString("state") + ":" + navigation.optString("destination")
                + ":" + navigation.optString("map_route_generation") + ":" + navigation.optString("map_viewport");
        if (!identity.equals(snapshotIdentity)) {
            snapshotIdentity = identity; snapshotGeneration++; lastCaptureMs = 0;
        }
        if (!snapshotCaptureSupported() || destroyed || !configured || !apiReady || !mapReady || pageFailed || !snapshotVisible()
                || web.getWidth() <= 0 || web.getHeight() <= 0) {
            snapshotGeneration++;
            captureAttempt++;
            capturePending = false;
            return; // Existing files expire and are checked against current navigation identity.
        }
        long now = SystemClock.elapsedRealtime();
        if (capturePending || now - lastCaptureMs < 2000) return;
        capturePending = true; lastCaptureMs = now;
        final long attempt = ++captureAttempt;
        final long page = generation, capture = snapshotGeneration, revision = renderRevision;
        // This callback includes preceding JS route/current/coarse-overlay updates.
        try { web.postVisualStateCallback(now, new WebView.VisualStateCallback() {
            @Override public void onComplete(long requestId) {
                if (attempt != captureAttempt) return;
                if (destroyed || page != generation || capture != snapshotGeneration || revision != renderRevision || !mapReady
                        || pageFailed || !snapshotVisible()) {
                    capturePending = false; return;
                }
                copyMapAfterDraw(navigation, writer, destination, page, capture, revision, attempt);
            }
        }); } catch (Exception ignored) {
            if (attempt == captureAttempt) { capturePending = false; captureAttempt++; snapshotGeneration++; }
        }
        // A backgrounded renderer may never acknowledge. Bound this read-only
        // export attempt and fence late callbacks/encoders by its own identity.
        main.postDelayed(new Runnable() { public void run() {
            if (capturePending && attempt == captureAttempt) {
                capturePending = false; captureAttempt++; snapshotGeneration++;
            }
        } }, 4000);
    }

    private boolean captureCurrent(long page, long capture, long revision, long attempt) {
        return attempt == captureAttempt && !destroyed && page == generation && capture == snapshotGeneration
                && revision == renderRevision && configured && apiReady && mapReady && !pageFailed && snapshotVisible();
    }

    private Rect mapSourceRect() {
        Rect visible = new Rect();
        if (!web.getLocalVisibleRect(visible) || visible.left != 0 || visible.top != 0
                || visible.right != web.getWidth() || visible.bottom != web.getHeight()) return null;
        int[] position = new int[2]; web.getLocationInWindow(position);
        return new Rect(position[0], position[1], position[0] + web.getWidth(), position[1] + web.getHeight());
    }

    private Rect navigationSourceRect() {
        if (!(getContext() instanceof Activity) || !snapshotVisible()) return null;
        View content = ((Activity) getContext()).findViewById(android.R.id.content);
        if (content == null || !content.isShown() || content.getWidth() <= 0 || content.getHeight() <= 0) return null;
        Rect visible = new Rect();
        if (!content.getLocalVisibleRect(visible) || visible.left != 0 || visible.top != 0
                || visible.right != content.getWidth() || visible.bottom != content.getHeight()) return null;
        int[] position = new int[2]; content.getLocationInWindow(position);
        return new Rect(position[0], position[1], position[0] + content.getWidth(), position[1] + content.getHeight());
    }

    private void copyMapAfterDraw(final JSONObject navigation, final Executor writer, final File destination,
                                  final long page, final long capture, final long revision, final long attempt) {
        // postVisualStateCallback says the updated WebView is ready to draw.
        // Wait for that draw before copying the Window's latest hardware buffer.
        final ViewTreeObserver observer = web.getViewTreeObserver();
        final ViewTreeObserver.OnDrawListener listener = new ViewTreeObserver.OnDrawListener() {
            private boolean posted;
            @Override public void onDraw() {
                if (posted) return; posted = true;
                final ViewTreeObserver.OnDrawListener self = this;
                main.post(new Runnable() { public void run() {
                    if (observer.isAlive()) observer.removeOnDrawListener(self);
                    if (!captureCurrent(page, capture, revision, attempt)) {
                        if (attempt == captureAttempt) capturePending = false;
                        return;
                    }
                    copyMapWindow(navigation, writer, destination, page, capture, revision, attempt);
                } });
            }
        };
        try {
            observer.addOnDrawListener(listener); web.invalidate();
            main.postDelayed(new Runnable() { public void run() {
                if (observer.isAlive()) observer.removeOnDrawListener(listener);
            } }, 4000);
        } catch (Exception ignored) {
            if (observer.isAlive()) observer.removeOnDrawListener(listener);
            if (attempt == captureAttempt) capturePending = false;
        }
    }

    private void copyMapWindow(final JSONObject navigation, final Executor writer, final File destination,
                               final long page, final long capture, final long revision, final long attempt) {
        if (!snapshotCaptureSupported() || !(getContext() instanceof Activity)) {
            if (attempt == captureAttempt) capturePending = false;
            return;
        }
        final Rect mapRect = mapSourceRect(), sourceRect = navigationSourceRect();
        if (mapRect == null || sourceRect == null || mapRect.isEmpty() || sourceRect.isEmpty() || !sourceRect.contains(mapRect)) {
            if (attempt == captureAttempt) capturePending = false;
            return;
        }
        Bitmap allocated = null;
        try {
            final Window window = ((Activity) getContext()).getWindow();
            double scale = Math.min(1.0, Math.min(1920.0 / Math.max(sourceRect.width(), sourceRect.height()),
                    Math.sqrt(2000000.0 / ((double) sourceRect.width() * sourceRect.height()))));
            int width = Math.max(1, (int) Math.floor(sourceRect.width() * scale));
            int height = Math.max(1, (int) Math.floor(sourceRect.height() * scale));
            allocated = Bitmap.createBitmap(width, height, Bitmap.Config.ARGB_8888);
            final Bitmap bitmap = allocated;
            WindowCopy.request(window, sourceRect, bitmap, new CopyFinished() {
                @Override public void complete(int result) {
                    // PixelCopy owns the bitmap until completion, including when
                    // our attempt timed out. Late completions only recycle it.
                    if (result != WindowCopy.SUCCESS || !captureCurrent(page, capture, revision, attempt)
                            || !sourceRect.equals(navigationSourceRect()) || !mapRect.equals(mapSourceRect())) {
                        bitmap.recycle();
                        if (attempt == captureAttempt) capturePending = false;
                        return;
                    }
                    final long capturedAt = SystemClock.elapsedRealtime();
                    try {
                        writer.execute(new Runnable() { public void run() {
                            Bitmap cropped = null, map = null;
                            try {
                                // Both exports come from this one hardware frame.
                                double sx = (double) bitmap.getWidth() / sourceRect.width();
                                double sy = (double) bitmap.getHeight() / sourceRect.height();
                                int left = Math.max(0, (int) Math.round((mapRect.left - sourceRect.left) * sx));
                                int top = Math.max(0, (int) Math.round((mapRect.top - sourceRect.top) * sy));
                                int right = Math.min(bitmap.getWidth(), (int) Math.round((mapRect.right - sourceRect.left) * sx));
                                int bottom = Math.min(bitmap.getHeight(), (int) Math.round((mapRect.bottom - sourceRect.top) * sy));
                                if (right <= left || bottom <= top) return;
                                cropped = Bitmap.createBitmap(bitmap, left, top, right - left, bottom - top);
                                double mapScale = Math.min(1.0, 960.0 / Math.max(cropped.getWidth(), cropped.getHeight()));
                                map = Bitmap.createScaledBitmap(cropped, Math.max(1, (int) Math.floor(cropped.getWidth() * mapScale)),
                                        Math.max(1, (int) Math.floor(cropped.getHeight() * mapScale)), true);
                                JSONObject mapValue = encodeSnapshot(map, "phone_navigation_map", capturedAt, navigation);
                                JSONObject screenValue = encodeSnapshot(bitmap, "phone_navigation_screen", capturedAt, navigation);
                                if (!destroyed && page == generation && capture == snapshotGeneration && revision == renderRevision) {
                                    atomicWrite(destination, mapValue.toString());
                                    if (!destroyed && page == generation && capture == snapshotGeneration && revision == renderRevision)
                                        atomicWrite(new File(destination.getParentFile(), "navigation_screen.json"), screenValue.toString());
                                }
                            } catch (Exception ignored) { /* Do not log pixels, SDK errors or configuration. */ }
                            finally {
                                if (map != null && map != cropped && map != bitmap) map.recycle();
                                if (cropped != null && cropped != bitmap) cropped.recycle();
                                bitmap.recycle(); main.post(new Runnable() { public void run() {
                                    if (attempt == captureAttempt) capturePending = false;
                                } });
                            }
                        } });
                    } catch (Exception ignored) {
                        bitmap.recycle(); if (attempt == captureAttempt) capturePending = false;
                    }
                }
            }, main);
        } catch (Exception ignored) {
            if (allocated != null) allocated.recycle();
            if (attempt == captureAttempt) capturePending = false;
        }
    }

    private interface CopyFinished { void complete(int result); }

    private static JSONObject encodeSnapshot(Bitmap bitmap, String source, long capturedAt, JSONObject navigation)
            throws IOException, JSONException {
        ByteArrayOutputStream image = new ByteArrayOutputStream();
        if (!bitmap.compress(Bitmap.CompressFormat.PNG, 100, image) || image.size() > 4 * 1024 * 1024)
            throw new IOException("Navigation image unavailable");
        return new JSONObject().put("schema_version", 1).put("source", source)
                .put("map_ready", true).put("coordinate_system", "gcj02").put("reference_only", true)
                .put("captured_elapsed_realtime_ms", capturedAt)
                .put("width", bitmap.getWidth()).put("height", bitmap.getHeight()).put("mime_type", "image/png")
                .put("navigation_snapshot", navigation)
                .put("png_base64", Base64.encodeToString(image.toByteArray(), Base64.NO_WRAP));
    }

    /** Keep API-26 PixelCopy linkage outside the class loaded by Android 6/7. */
    @android.annotation.TargetApi(26)
    private static final class WindowCopy {
        static final int SUCCESS = PixelCopy.SUCCESS;
        static void request(Window window, Rect rectangle, Bitmap bitmap, final CopyFinished result, Handler handler) {
            PixelCopy.request(window, rectangle, bitmap, new PixelCopy.OnPixelCopyFinishedListener() {
                @Override public void onPixelCopyFinished(int code) { result.complete(code); }
            }, handler);
        }
    }

    @Override protected void onVisibilityChanged(View changedView, int visibility) {
        super.onVisibilityChanged(changedView, visibility);
        if (visibility != View.VISIBLE) { snapshotGeneration++; captureAttempt++; capturePending = false; }
    }

    @Override protected void onWindowVisibilityChanged(int visibility) {
        super.onWindowVisibilityChanged(visibility);
        if (visibility != View.VISIBLE) { snapshotGeneration++; captureAttempt++; capturePending = false; }
    }

    @Override protected void onSizeChanged(int w, int h, int oldw, int oldh) {
        super.onSizeChanged(w, h, oldw, oldh);
        // Bounds were measured for the prior layout. A resized screenshot must
        // not carry that old field of view as if it were still exact.
        if ((w != oldw || h != oldh) && viewportSnapshot != null
                && "applied".equals(viewportSnapshot.optString("status"))) {
            viewportSnapshot = null; invalidateViewport();
            if (viewportPublisher != null) main.post(viewportPublisher);
        }
        if (web != null) evaluate("window.PhoneMap&&window.PhoneMap.resize();");
    }

    void destroy() {
        if (destroyed) return;
        destroyed = true; cancelAll("destroyed");
        snapshotGeneration++;
        synchronized (lock) { generation++; }
        webKey = ""; securityCode = ""; configured = false; identity = "";
        apiReady = false; mapReady = false; setStatus("error", "destroyed");
        web.stopLoading(); web.removeJavascriptInterface("PhoneMapBridge");
        web.clearHistory(); web.clearCache(true); web.destroy();
    }

    private void cancelJavaScript(final String id, final long page) {
        main.post(new Runnable() { public void run() {
            if (!destroyed && page == generation) evaluate("window.PhoneMap&&window.PhoneMap.cancel(" + JSONObject.quote(id) + ");");
        } });
    }

    private void finishFailure(Pending item, String error) {
        synchronized (lock) {
            if (pending.get(item.id) != item) return;
            pending.remove(item.id); item.fail(error);
        }
    }

    private void cancelAll(String error) {
        synchronized (lock) {
            for (Pending item : pending.values()) item.fail(error);
            pending.clear();
        }
    }

    private void failPage(final String code) {
        if (Looper.myLooper() != Looper.getMainLooper()) { main.post(new Runnable() { public void run() { failPage(code); } }); return; }
        if (destroyed) return;
        apiReady = false; mapReady = false; pageFailed = true; cancelAll(controlledCode(code));
        setStatus("error", controlledCode(code));
    }

    private void evaluate(final String script) {
        if (Looper.myLooper() != Looper.getMainLooper()) { main.post(new Runnable() { public void run() { evaluate(script); } }); return; }
        if (!destroyed) web.evaluateJavascript(script, null);
    }

    private void setStatus(String state, String error) {
        String text = "ready".equals(state) ? "道路地图已加载；地图显示不代表导航已开始"
                : "missing_key".equals(state) ? "请配置高德 Web 端 Key 和安全密钥"
                : "loading".equals(state) ? "道路地图服务加载中…"
                : "道路地图暂不可用，可切换示意图；请检查网络或网页 Key 配置";
        status.setText(text);
        try {
            String value = new JSONObject().put("configured", configured).put("api_ready", apiReady)
                    .put("map_ready", mapReady).put("state", state).put("error_code", error).toString();
            if (!value.equals(lastStatus)) { atomicWrite(statusFile, value); lastStatus = value; }
        } catch (Exception ignored) { /* Status must never dump request/configuration content. */ }
    }

    private static String controlledCode(String code) {
        if (code != null && code.matches("api_key_missing|sdk_unavailable|map_timeout|asset_missing|ssl_error|timeout|cancelled|invalid_request|invalid_response|api_rejected|network_error|response_too_large|config_changed|destroyed|busy|main_thread|location_unavailable|map_render_timeout")) return code;
        return "api_rejected";
    }

    private static AmapClient.Failure failure(String code) {
        return new AmapClient.Failure(controlledCode(code), "高德网页地图服务暂不可用，请检查配置和网络后重试");
    }

    private static boolean validCredential(String value) { return value != null && value.matches("[A-Za-z0-9_-]{8,256}"); }
    private static JSONArray pair(AmapClient.Point point) throws JSONException { return new JSONArray().put(point.lon).put(point.lat); }

    private static boolean allowedResource(String value) {
        if (ORIGIN.equals(value) || value.startsWith("blob:" + ORIGIN)) return true;
        Uri uri = Uri.parse(value);
        if (!"https".equals(uri.getScheme())) return false;
        String host = uri.getHost();
        return host != null && (host.equals("amap.com") || host.endsWith(".amap.com")
                || host.equals("autonavi.com") || host.endsWith(".autonavi.com"));
    }

    private static WebResourceResponse blocked() {
        return new WebResourceResponse("text/plain", "UTF-8", new ByteArrayInputStream(new byte[0]));
    }

    private static String read(File file, int max) throws IOException {
        if (!file.isFile() || file.length() > max) throw new IOException("Configuration unavailable");
        InputStream in = new FileInputStream(file);
        try { return read(in, max); } finally { in.close(); }
    }
    private static String read(InputStream in, int max) throws IOException {
        ByteArrayOutputStream out = new ByteArrayOutputStream(); byte[] buffer = new byte[4096]; int count;
        while ((count = in.read(buffer)) != -1) {
            if (out.size() + count > max) throw new IOException("Private file exceeds size limit");
            out.write(buffer, 0, count);
        }
        return out.toString("UTF-8");
    }
    private static void atomicWrite(File file, String text) throws IOException {
        File parent = file.getParentFile();
        if (!parent.isDirectory() && !parent.mkdirs()) throw new IOException("Private storage unavailable");
        File temp = File.createTempFile(".phone-map-", ".tmp", parent);
        try {
            temp.setReadable(false, false); temp.setWritable(false, false);
            temp.setReadable(true, true); temp.setWritable(true, true);
            FileOutputStream out = new FileOutputStream(temp);
            try { out.write(text.getBytes("UTF-8")); out.flush(); out.getFD().sync(); } finally { out.close(); }
            if (!temp.renameTo(file)) throw new IOException("Unable to save private configuration");
        } finally { if (temp.exists()) temp.delete(); }
    }
    private static String digest(String value) throws Exception {
        byte[] bytes = MessageDigest.getInstance("SHA-256").digest(value.getBytes("UTF-8"));
        StringBuilder result = new StringBuilder();
        for (byte item : bytes) result.append(String.format(java.util.Locale.US, "%02x", item & 255));
        return result.toString();
    }
}
