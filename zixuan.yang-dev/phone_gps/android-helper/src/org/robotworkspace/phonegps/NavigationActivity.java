package org.robotworkspace.phonegps;

import android.Manifest;
import android.app.Activity;
import android.app.AlertDialog;
import android.content.Context;
import android.content.DialogInterface;
import android.content.Intent;
import android.content.pm.PackageManager;
import android.location.Location;
import android.location.LocationListener;
import android.location.LocationManager;
import android.os.Bundle;
import android.os.Handler;
import android.os.Looper;
import android.os.SystemClock;
import android.text.InputType;
import android.text.TextUtils;
import android.view.View;
import android.view.WindowManager;
import android.view.inputmethod.InputMethodManager;
import android.widget.Button;
import android.widget.EditText;
import android.widget.LinearLayout;
import android.widget.FrameLayout;
import android.widget.ScrollView;
import android.widget.TextView;
import android.widget.Toast;
import android.widget.CheckBox;
import android.widget.CompoundButton;
import org.json.JSONArray;
import org.json.JSONException;
import org.json.JSONObject;
import java.io.ByteArrayOutputStream;
import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.util.List;
import java.util.ArrayList;
import java.util.Date;
import java.util.Locale;
import java.util.UUID;
import java.text.SimpleDateFormat;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;

/** Phone-side walking guidance. Never sends a motor/velocity command. */
public final class NavigationActivity extends Activity {
    private static final int PERMISSION = 51;
    private static final int COARSE_PERMISSION = 52;
    private static final long MAX_FIX_AGE_MS = RouteFixPolicy.MAX_AGE_MS;
    private final Handler handler = new Handler(Looper.getMainLooper());
    private final ExecutorService network = Executors.newSingleThreadExecutor();
    private final ExecutorService writer = Executors.newSingleThreadExecutor();
    private final ExecutorService mapControls = Executors.newSingleThreadExecutor();
    private AmapClient api;
    private LocationManager manager;
    private EditText longitude, latitude, destinationName, city, webKeyInput, securityInput, waypointInput, routeNameInput;
    private TextView statusView, guidanceView;
    private TextView mapNavigationStatus;
    private TextView coarseStatusView;
    private CheckBox coarseEnabled;
    private boolean updatingCoarseUi;
    private CoarseLocationModule coarseModule;
    private JSONObject coarseSnapshot;
    private RouteView routeView;
    private PhoneMapView phoneMapView;
    private ScrollView contentScroll;
    private LinearLayout settingsSection, mapSection;
    private FrameLayout mapFrame;
    private Button mapJumpButton;
    private boolean roadMapMode = true;
    private boolean mapPanelVisible;
    // A non-secret configuration fingerprint. JsAmapClient ignores this compatibility
    // argument; actual Web credentials stay inside PhoneMapView's private config flow.
    private String configIdentity = "", sessionId = UUID.randomUUID().toString();
    private String state = "idle", message = "请输入目的地，然后开始步行导航", errorCode = "";
    private AmapClient.Point destination, mapPoint, committedPlanningOrigin;
    private String destinationLabel = "";
    private volatile Location lastFix;
    private RouteLocationSource routeLocation;
    private PhoneCompass compass;
    // Raw GPS belongs to the map activity, independently of a navigation target.
    private Location gpsFix;
    private String gpsRequestId = "navigation_gps", gpsProviderMode = "gps";
    private float gpsTargetAccuracy = 10f;
    private boolean gpsPermissionRequested;
    private long nextGpsAttempt;
    private Location mapFix;
    private RouteModel route;
    private static final class ConfirmedRoad {
        final RouteModel route;
        final Location fix;
        final AmapClient.Point point;
        final RouteModel.Progress progress;
        ConfirmedRoad(RouteModel route, Location fix, AmapClient.Point point, RouteModel.Progress progress) {
            this.route = route; this.fix = new Location(fix); this.point = point; this.progress = progress;
        }
    }
    private ConfirmedRoad confirmedRoad;
    private RouteStore routeStore;

    // An automatic replan remains private until the main thread commits it for this generation.
    private static final class RouteOffer {
        final RouteModel model;
        final AmapClient.Point origin, target;
        final String name;
        final List<AmapClient.Point> waypoints;
        final int waypointBase;
        WalkingRouteHandoff handoff;

        RouteOffer(RouteModel model, AmapClient.Point origin, AmapClient.Point target,
                   String name, List<AmapClient.Point> waypoints, int waypointBase) {
            this.model = model;
            this.origin = origin;
            this.target = target;
            this.name = name;
            this.waypoints = waypoints;
            this.waypointBase = waypointBase;
        }
    }
    private RouteOffer pendingRoute;

    private List<AmapClient.Point> waypoints = new ArrayList<AmapClient.Point>();
    private String targetRequestId = "", targetUpdateStatus = "";
    private JSONArray targetWaypoints = new JSONArray();
    private int waypointCursor, routeWaypointBase, planningWaypointCount;
    private String routeId = "", routeVersion = "", routeName = "";
    private String storageNotice = "";
    private boolean routeSaved, previewOnly, requiresPlan;
    private RouteModel.Progress progress;
    private boolean active, listening, busy, destroyed, needReplan, apiFailed;
    private volatile long generation;
    private long seq, nextNetworkAttempt, nextPlanAllowed, convertedFixNanos;

    private final LocationListener listener = new LocationListener() {
        @Override public void onLocationChanged(Location value) {
            if (value == null || destroyed || !LocationManager.GPS_PROVIDER.equals(value.getProvider())) return;
            if (gpsFix == null || value.getElapsedRealtimeNanos() > gpsFix.getElapsedRealtimeNanos()) {
                try { new AmapClient.Point(value.getLongitude(), value.getLatitude()); }
                catch (IllegalArgumentException invalid) { return; }
                gpsFix = new Location(value);
            }
        }
        @Override public void onStatusChanged(String provider, int status, Bundle extras) { }
        @Override public void onProviderEnabled(String provider) { }
        @Override public void onProviderDisabled(String provider) { }
    };

    private final Runnable tick = new Runnable() {
        @Override public void run() {
            if (destroyed) return;
            if (!listening && SystemClock.elapsedRealtime() >= nextGpsAttempt
                    && checkSelfPermission(Manifest.permission.ACCESS_FINE_LOCATION) == PackageManager.PERMISSION_GRANTED)
                ensureGpsSubscription();
            if (active) {
                lastFix = checkSelfPermission(Manifest.permission.ACCESS_FINE_LOCATION) == PackageManager.PERMISSION_GRANTED
                        ? routeLocation.current(gpsFix) : null;
                if (configIdentity.isEmpty()) setState("api_key_missing", "请配置高德 Web 端 Key 和安全密钥", "api_key_missing");
                else {
                    String issue = fixIssue();
                    if (issue != null) setState("waiting_location", issue, "location_unavailable");
                    else {
                        if (mapFix != null && age(mapFix) > MAX_FIX_AGE_MS && "navigating".equals(state))
                            setState("waiting_location", "高德转换位置已过期，等待新的转换结果", "stale_map_position");
                        if (!busy && SystemClock.elapsedRealtime() >= nextNetworkAttempt) {
                            boolean plan = requiresPlan || route == null || (needReplan && SystemClock.elapsedRealtime() >= nextPlanAllowed);
                            if (plan || lastFix.getElapsedRealtimeNanos() > convertedFixNanos) requestUpdate(plan);
                        }
                    }
                }
            }
            publish();
            handler.postDelayed(this, 1000);
        }
    };

    @Override public void onCreate(Bundle saved) {
        super.onCreate(saved);
        JSONObject previousRoute = null;
        if (getIntent().getBooleanExtra("resume_after_update", false)) {
            try { previousRoute = new JSONObject(readBounded(new File(getFilesDir(), "navigation.json"), 1000000)); }
            catch (Exception unreadable) { previousRoute = null; }
            getIntent().removeExtra("resume_after_update");
        }
        getWindow().addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON);
        manager = (LocationManager) getSystemService(Context.LOCATION_SERVICE);
        routeLocation = new RouteLocationSource(manager);
        compass = new PhoneCompass((android.hardware.SensorManager) getSystemService(Context.SENSOR_SERVICE));
        try { routeStore = new RouteStore(getFilesDir()); }
        catch (Exception ignored) { routeStore = null; }
        createUi();
        coarseModule = new CoarseLocationModule(this, api);
        loadKey(); showMapPanel(true);
        if (previousRoute != null) resumeAfterUpdate(previousRoute);
        else handleIntent(getIntent());
        ensureGpsSubscription(); handler.post(tick);
    }

    @Override protected void onNewIntent(Intent intent) {
        super.onNewIntent(intent); setIntent(intent);
        if ("gps_stream".equals(intent.getStringExtra("navigation_action"))) { handleIntent(intent); return; }
        if (phoneMapView != null) phoneMapView.reloadConfig();
        if (coarseModule != null) coarseModule.reloadConfig();
        loadKey(); handleIntent(intent);
        if (active && !configIdentity.isEmpty() && !listening) beginLocation();
    }

    private EditText field(LinearLayout parent, String hint, int type) {
        EditText view = new EditText(this); view.setHint(hint); view.setTextSize(16);
        view.setSingleLine(true); view.setInputType(type); parent.addView(view); return view;
    }
    private void createUi() {
        LinearLayout root = new LinearLayout(this); root.setOrientation(LinearLayout.VERTICAL);
        root.setPadding(dp(12), dp(8), dp(12), 0); setContentView(root);
        LinearLayout toolbar = new LinearLayout(this); root.addView(toolbar);
        TextView title = new TextView(this); title.setText("手机步行导航"); title.setTextSize(23);
        toolbar.addView(title, new LinearLayout.LayoutParams(0, -2, 1f));
        mapJumpButton = new Button(this); mapJumpButton.setText("查看地图"); toolbar.addView(mapJumpButton);
        // The map is a full-height sibling of the settings scroll view, never a
        // tall item inside it. Both panels remain measured while INVISIBLE.
        FrameLayout panels = new FrameLayout(this); root.addView(panels, new LinearLayout.LayoutParams(-1, 0, 1f));
        contentScroll = new ScrollView(this); panels.addView(contentScroll, new FrameLayout.LayoutParams(-1, -1));
        settingsSection = new LinearLayout(this); settingsSection.setOrientation(LinearLayout.VERTICAL);
        settingsSection.setPadding(0, dp(8), 0, dp(18)); contentScroll.addView(settingsSection);
        settingsSection.setFocusableInTouchMode(true);
        final LinearLayout column = settingsSection;
        TextView note = new TextView(this);
        note.setText("一组高德 Web 端 Key + 安全密钥，用于道路地图、搜索、坐标转换和步行规划。\n目的地 / 途经点使用 GCJ02；先确认地点，再开始步行导航。");
        column.addView(note);
        coarseEnabled = new CheckBox(this); coarseEnabled.setText("启用粗定位参考（独立开关，不作为导航指令）");
        coarseEnabled.setChecked(true); column.addView(coarseEnabled);
        coarseEnabled.setOnCheckedChangeListener(new CompoundButton.OnCheckedChangeListener() {
            @Override public void onCheckedChanged(CompoundButton view, boolean enabled) {
                if (updatingCoarseUi || coarseModule == null) return;
                try {
                    String provider = coarseSnapshot == null ? "system" : coarseSnapshot.optString("provider_id", "system");
                    coarseModule.configure(enabled, provider);
                    if (enabled) requestCoarsePermission();
                } catch (Exception failedConfig) { toast("粗定位设置保存失败，请重试"); }
                publish();
            }
        });
        coarseStatusView = new TextView(this); coarseStatusView.setTextSize(14); column.addView(coarseStatusView);
        Button coarsePermission = new Button(this); coarsePermission.setText("检查 / 授予粗定位权限"); column.addView(coarsePermission);
        coarsePermission.setOnClickListener(new View.OnClickListener() {
            @Override public void onClick(View v) { requestCoarsePermission(); }
        });
        destinationName = field(column, "目的地名称 / 搜索关键字", InputType.TYPE_CLASS_TEXT);
        city = field(column, "搜索城市（建议填写，避免同名地点）", InputType.TYPE_CLASS_TEXT);
        Button search = new Button(this); search.setText("搜索并选择目的地"); column.addView(search);
        search.setOnClickListener(new View.OnClickListener() {
            @Override public void onClick(View v) { searchDestination(); }
        });
        longitude = field(column, "目的地经度 GCJ02", InputType.TYPE_CLASS_NUMBER | InputType.TYPE_NUMBER_FLAG_DECIMAL | InputType.TYPE_NUMBER_FLAG_SIGNED);
        latitude = field(column, "目的地纬度 GCJ02", InputType.TYPE_CLASS_NUMBER | InputType.TYPE_NUMBER_FLAG_DECIMAL | InputType.TYPE_NUMBER_FLAG_SIGNED);
        waypointInput = field(column, "途经点（可选，最多 8 个）\n每行 GCJ02 经度,纬度", InputType.TYPE_CLASS_TEXT | InputType.TYPE_TEXT_FLAG_MULTI_LINE);
        waypointInput.setSingleLine(false); waypointInput.setMinLines(2); waypointInput.setMaxLines(5);
        routeNameInput = field(column, "路线名称（可选，完整规划成功后自动保存）", InputType.TYPE_CLASS_TEXT);
        LinearLayout buttons = new LinearLayout(this); column.addView(buttons);
        Button start = new Button(this); start.setText("开始导航"); buttons.addView(start);
        start.setOnClickListener(new View.OnClickListener() {
            @Override public void onClick(View v) { startFromUi(null); }
        });
        Button stop = new Button(this); stop.setText("停止导航"); buttons.addView(stop);
        stop.setOnClickListener(new View.OnClickListener() {
            @Override public void onClick(View v) { stopNavigation("stopped", "导航已停止"); }
        });
        Button gps = new Button(this); gps.setText("地图与 GPS"); buttons.addView(gps);
        gps.setOnClickListener(new View.OnClickListener() {
            @Override public void onClick(View v) { showMapPanel(true); }
        });
        Button history = new Button(this); history.setText("历史路线：预览 / 加载 / 删除"); column.addView(history);
        history.setOnClickListener(new View.OnClickListener() {
            @Override public void onClick(View v) { showRouteHistory(); }
        });
        statusView = new TextView(this); statusView.setTextSize(17); statusView.setPadding(0, 12, 0, 12); column.addView(statusView);
        guidanceView = new TextView(this); guidanceView.setTextSize(20); column.addView(guidanceView);
        webKeyInput = field(column, "高德 Web 端（JSAPI）Key", InputType.TYPE_CLASS_TEXT | InputType.TYPE_TEXT_VARIATION_PASSWORD);
        securityInput = field(column, "安全密钥 securityJsCode（同一组）", InputType.TYPE_CLASS_TEXT | InputType.TYPE_TEXT_VARIATION_PASSWORD);
        webKeyInput.setSaveEnabled(false); securityInput.setSaveEnabled(false);
        Button save = new Button(this); save.setText("保存地图与导航配置"); column.addView(save);
        save.setOnClickListener(new View.OnClickListener() {
            @Override public void onClick(View v) { saveKey(); }
        });
        mapSection = new LinearLayout(this); mapSection.setOrientation(LinearLayout.VERTICAL);
        mapSection.setPadding(0, dp(2), 0, 0); panels.addView(mapSection, new FrameLayout.LayoutParams(-1, -1));
        mapSection.setVisibility(View.INVISIBLE);
        mapNavigationStatus = new TextView(this); mapNavigationStatus.setTextSize(14);
        mapNavigationStatus.setMaxLines(3); mapNavigationStatus.setEllipsize(TextUtils.TruncateAt.END);
        mapNavigationStatus.setPadding(0, dp(2), 0, dp(2)); mapSection.addView(mapNavigationStatus);
        LinearLayout mapModes = new LinearLayout(this); mapSection.addView(mapModes);
        Button road = new Button(this); road.setText("道路地图");
        road.setMinHeight(0); road.setMinimumHeight(0); road.setPadding(dp(8), 0, dp(8), 0);
        mapModes.addView(road, new LinearLayout.LayoutParams(0, dp(36), 1f));
        road.setOnClickListener(new View.OnClickListener() {
            @Override public void onClick(View v) { showRoadMap(true); }
        });
        Button schematic = new Button(this); schematic.setText("路线示意");
        schematic.setMinHeight(0); schematic.setMinimumHeight(0); schematic.setPadding(dp(8), 0, dp(8), 0);
        mapModes.addView(schematic, new LinearLayout.LayoutParams(0, dp(36), 1f));
        schematic.setOnClickListener(new View.OnClickListener() {
            @Override public void onClick(View v) { showRoadMap(false); }
        });
        mapFrame = new FrameLayout(this); mapFrame.setFocusableInTouchMode(true);
        mapSection.addView(mapFrame, new LinearLayout.LayoutParams(-1, 0, 1f));
        phoneMapView = new PhoneMapView(this);
        mapFrame.addView(phoneMapView, new FrameLayout.LayoutParams(-1, -1));
        routeView = new RouteView(this); mapFrame.addView(routeView, new FrameLayout.LayoutParams(-1, -1));
        routeView.setVisibility(View.INVISIBLE);
        api = new JsAmapClient(phoneMapView);
        mapJumpButton.setOnClickListener(new View.OnClickListener() {
            @Override public void onClick(View v) {
                InputMethodManager keyboard = (InputMethodManager) getSystemService(Context.INPUT_METHOD_SERVICE);
                if (keyboard != null) keyboard.hideSoftInputFromWindow(contentScroll.getWindowToken(), 0);
                showMapPanel(!mapPanelVisible);
            }
        });
    }

    private int dp(int value) { return (int) (value * getResources().getDisplayMetrics().density + 0.5f); }

    private void showMapPanel(boolean map) {
        mapPanelVisible = map;
        contentScroll.setVisibility(map ? View.INVISIBLE : View.VISIBLE);
        mapSection.setVisibility(map ? View.VISIBLE : View.INVISIBLE);
        mapJumpButton.setText(map ? "回到设置" : "查看地图");
        if (map) mapFrame.requestFocus(); else settingsSection.requestFocus();
        publish();
    }

    private void showRoadMap(boolean road) {
        roadMapMode = road;
        // INVISIBLE keeps the WebView measured and its JS services alive. Changing
        // the displayed map must never pause/cancel the navigation provider.
        phoneMapView.setVisibility(road ? View.VISIBLE : View.INVISIBLE);
        routeView.setVisibility(road ? View.INVISIBLE : View.VISIBLE);
        publish();
    }

    private void handleIntent(Intent intent) {
        if ("gps_stream".equals(intent.getStringExtra("navigation_action"))) {
            String requestedId = intent.getStringExtra("request_id");
            if (requestedId != null && requestedId.matches("[A-Za-z0-9_-]{1,128}")) gpsRequestId = requestedId;
            String requestedMode = intent.getStringExtra("provider_mode");
            gpsProviderMode = "auto".equals(requestedMode) || "network".equals(requestedMode) ? requestedMode : "gps";
            float requestedAccuracy = intent.getFloatExtra("target_accuracy_m", 10f);
            if (!Float.isNaN(requestedAccuracy) && !Float.isInfinite(requestedAccuracy))
                gpsTargetAccuracy = Math.max(1f, Math.min(1000f, requestedAccuracy));
            ensureGpsSubscription(); publish(); return;
        }
        if ("view_command".equals(intent.getStringExtra("navigation_action"))) {
            showMapPanel(true); showRoadMap(true);
            phoneMapView.setViewport(intent.getStringExtra("viewport_json"), mapControls,
                    new Runnable() { public void run() { if (!destroyed) publish(); } });
            return;
        }
        if ("target_command".equals(intent.getStringExtra("navigation_action"))) {
            handleTargetCommand(intent.getStringExtra("target_command_json")); return;
        }
        if ("reload".equals(intent.getStringExtra("coarse_action"))) {
            if (coarseModule != null) coarseModule.reloadConfig();
            publish(); return;
        }
        String routeAction = intent.getStringExtra("route_action");
        if (routeAction != null) { handleRouteAction(intent, routeAction); return; }
        String action = intent.getStringExtra("navigation_action");
        if ("check_api".equals(action)) { MapApiCheck.run(this, api, configIdentity); return; }
        if ("stop".equals(action)) { stopNavigation("stopped", "导航已停止"); return; }
        if (!"start".equals(action)) {
            if (configIdentity.isEmpty()) setState("api_key_missing", "请配置高德 Web 端 Key 和安全密钥", "api_key_missing");
            publish(); return;
        }
        String lon = intent.getStringExtra("destination_longitude"), lat = intent.getStringExtra("destination_latitude");
        String name = intent.getStringExtra("destination_name");
        try {
            String rawWaypoints = intent.getStringExtra("waypoints_json");
            if (rawWaypoints != null && rawWaypoints.length() > 16384) throw new IllegalArgumentException();
            setWaypointText(RouteStore.parseWaypoints(new JSONArray(rawWaypoints == null ? "[]" : rawWaypoints)));
        } catch (Exception invalid) {
            toast("途经点格式无效：需要最多 8 个 GCJ02 [经度,纬度] 数组"); return;
        }
        longitude.setText(lon == null ? "" : lon); latitude.setText(lat == null ? "" : lat);
        destinationName.setText(name == null ? "" : name);
        routeNameInput.setText(name == null ? "" : name);
        if ((lon == null || lat == null) && name != null && !name.trim().isEmpty()) searchDestination(intent.getStringExtra("session_id"));
        else startFromUi(intent.getStringExtra("session_id"));
    }

    private void handleTargetCommand(String raw) {
        JSONObject receipt = NavigationTargetCommand.execute(getFilesDir(), raw, new NavigationTargetCommand.Target() {
            @Override public void apply(NavigationTargetCommand.Command command) throws Exception { applyTargetCommand(command); }
            @Override public String navigationState() { return state; }
            @Override public String sessionId() { return sessionId; }
        });
        if (receipt == null || "unknown".equals(receipt.optString("status")))
            toast("目标命令结果未知；请读取当前目标后再决定是否重试");
        else if ("request_conflict".equals(receipt.optString("status")))
            toast("请求标识已用于其他目标；现有目标保持不变");
        else if (!receipt.optBoolean("accepted", false)) toast("目标命令无效；现有目标保持不变");
        else if (receipt.optBoolean("replayed", false)) toast("已返回历史目标回执；没有重新设置当前目标");
        else toast("clear".equals(receipt.optString("action")) ? "目标已清除；粗定位开关保持不变"
                : receipt.optBoolean("start_requested", false) ? "目标已接收，已请求手机导航；请检查定位状态" : "目标已设置；尚未开始导航");
        publish();
    }

    private void applyTargetCommand(NavigationTargetCommand.Command command) throws Exception {
        // Prepare every normalized value before changing the live session or UI.
        AmapClient.Point requestedDestination = command.destination == null ? null
                : new AmapClient.Point(command.destination.longitude, command.destination.latitude);
        List<AmapClient.Point> requestedWaypoints = new ArrayList<AmapClient.Point>();
        for (NavigationTargetCommand.TargetPoint point : command.waypoints)
            requestedWaypoints.add(new AmapClient.Point(point.longitude, point.latitude));
        JSONArray normalizedWaypoints = command.waypointJson();
        String requestedName = command.destination == null ? "" : command.destination.name;
        stopNavigation("idle", requestedDestination == null ? "目标已清除；未开始导航" : "目标已接收；尚未开始导航");
        route = null; progress = null; previewOnly = false; requiresPlan = false;
        mapPoint = null; mapFix = null; lastFix = null;
        routeId = routeVersion = routeName = storageNotice = ""; routeSaved = false;
        waypointCursor = routeWaypointBase = 0; planningWaypointCount = requestedWaypoints.size();
        convertedFixNanos = 0; nextNetworkAttempt = nextPlanAllowed = 0;
        destination = requestedDestination; destinationLabel = requestedName; waypoints = requestedWaypoints;
        sessionId = UUID.randomUUID().toString();
        longitude.setText(destination == null ? "" : Double.toString(destination.lon));
        latitude.setText(destination == null ? "" : Double.toString(destination.lat));
        destinationName.setText(requestedName); routeNameInput.setText(requestedName); setWaypointText(waypoints);
        try { if (command.startNavigation) startFromUi(null); }
        finally {
            targetRequestId = command.requestId;
            targetUpdateStatus = "clear".equals(command.action) ? "cleared" : "accepted";
            targetWaypoints = normalizedWaypoints;
            publish();
        }
    }

    private void adoptLegacyTarget(List<AmapClient.Point> points) {
        JSONArray normalized = new JSONArray();
        try { for (AmapClient.Point point : points) normalized.put(point.json("gcj02").put("name", "")); }
        catch (JSONException impossible) { throw new IllegalStateException("Invalid target metadata"); }
        targetRequestId = ""; targetUpdateStatus = ""; targetWaypoints = normalized;
    }

    private void loadKey() {
        String previous = configIdentity;
        configIdentity = phoneMapView != null && phoneMapView.hasConfiguration()
                ? phoneMapView.configurationIdentity() : "";
        if (active && !configIdentity.equals(previous)) {
            generation++; pendingRoute = null; busy = false; apiFailed = false; route = null; progress = null;
            needReplan = false; convertedFixNanos = 0; nextNetworkAttempt = 0;
        }
        if (webKeyInput != null) webKeyInput.setHint(configIdentity.isEmpty()
                ? "高德 Web 端（JSAPI）Key · 尚未配置" : "Web 端 Key 已配置；输入新值可替换");
        if (securityInput != null) securityInput.setHint(configIdentity.isEmpty()
                ? "安全密钥 securityJsCode · 尚未配置" : "安全密钥已配置；输入新值可替换");
    }

    private void saveKey() {
        final String value = webKeyInput.getText().toString().trim();
        final String security = securityInput.getText().toString().trim();
        if (value.isEmpty() || security.isEmpty() || value.length() > 256 || security.length() > 256
                || value.matches(".*\\s+.*") || security.matches(".*\\s+.*")) {
            toast("请输入同一组 Web 端（JSAPI）Key 和安全密钥"); return;
        }
        try {
            phoneMapView.configure(value, security);
            configIdentity = phoneMapView.configurationIdentity();
            webKeyInput.setText(""); securityInput.setText("");
            loadKey();
            generation++; pendingRoute = null; busy = false; apiFailed = false; route = null; progress = null;
            convertedFixNanos = 0; nextNetworkAttempt = 0;
            setState(active ? "waiting_location" : "idle", "一组地图与导航配置已保存到手机私有文件", "");
            if (active) beginLocation();
        } catch (Exception e) { toast("地图与导航配置保存失败，请重试"); }
        publish();
    }

    private void startFromUi(String requestedSession) {
        AmapClient.Point point;
        List<AmapClient.Point> requestedWaypoints;
        try { point = new AmapClient.Point(Double.parseDouble(longitude.getText().toString().trim()),
                Double.parseDouble(latitude.getText().toString().trim()));
            requestedWaypoints = readWaypoints();
        }
        catch (Exception invalid) {
            toast("目的地或途经点无效，请检查 GCJ02 坐标及最多 8 个途经点"); return;
        }
        adoptLegacyTarget(requestedWaypoints);
        generation++; pendingRoute = null; busy = false; active = true; apiFailed = false; needReplan = false;
        // Keep the prior complete route object until its replacement is complete.
        // It is never exposed as guidance for this new target while planning.
        requiresPlan = true; previewOnly = false;
        progress = null; mapPoint = null; mapFix = null; lastFix = null;
        waypoints = requestedWaypoints; waypointCursor = routeWaypointBase = 0;
        planningWaypointCount = waypoints.size();
        routeSaved = false; routeId = routeVersion = "";
        storageNotice = "";
        routeName = routeNameInput.getText().toString().trim();
        if (routeName.length() > 200) routeName = routeName.substring(0, 200);
        convertedFixNanos = 0; nextNetworkAttempt = nextPlanAllowed = 0;
        destination = point; destinationLabel = destinationName.getText().toString().trim();
        if (routeName.isEmpty()) routeName = destinationLabel.isEmpty() ? "步行路线" : destinationLabel;
        sessionId = requestedSession == null || requestedSession.trim().isEmpty()
                ? UUID.randomUUID().toString() : requestedSession.substring(0, Math.min(128, requestedSession.length()));
        loadKey();
        if (configIdentity.isEmpty()) setState("api_key_missing", "请先配置高德 Web 端 Key 和安全密钥", "api_key_missing");
        else beginLocation();
        publish();
    }

    private void beginLocation() {
        ensureGpsSubscription();
        if (active) setState("waiting_location", "等待符合精度要求的手机定位", "");
    }

    private void ensureGpsSubscription() {
        if (destroyed || listening) return;
        if (checkSelfPermission(Manifest.permission.ACCESS_FINE_LOCATION) != PackageManager.PERMISSION_GRANTED) {
            if (!gpsPermissionRequested) {
                gpsPermissionRequested = true;
                requestPermissions(new String[]{Manifest.permission.ACCESS_FINE_LOCATION,
                        Manifest.permission.ACCESS_COARSE_LOCATION}, PERMISSION);
            }
            return;
        }
        nextGpsAttempt = SystemClock.elapsedRealtime() + 5000;
        try {
            manager.requestLocationUpdates(LocationManager.GPS_PROVIDER, 1000L, 0f, listener, Looper.getMainLooper());
            listening = true;
        } catch (Exception ignored) { listening = false; }
    }

    @Override public void onRequestPermissionsResult(int code, String[] permissions, int[] results) {
        super.onRequestPermissionsResult(code, permissions, results);
        if (coarseModule != null) coarseModule.reloadConfig();
        if (code == COARSE_PERMISSION) { publish(); return; }
        if (code != PERMISSION) return;
        if (checkSelfPermission(Manifest.permission.ACCESS_FINE_LOCATION) == PackageManager.PERMISSION_GRANTED) ensureGpsSubscription();
        else if (active) setState("waiting_location", "精确位置权限未获授予，不能开始步行导航", "permission_denied");
        publish();
    }

    private void requestCoarsePermission() {
        if (checkSelfPermission(Manifest.permission.ACCESS_FINE_LOCATION) == PackageManager.PERMISSION_GRANTED
                || checkSelfPermission(Manifest.permission.ACCESS_COARSE_LOCATION) == PackageManager.PERMISSION_GRANTED) {
            if (coarseModule != null) coarseModule.reloadConfig();
            toast("已有定位权限；粗定位状态会独立更新"); publish(); return;
        }
        requestPermissions(new String[]{Manifest.permission.ACCESS_COARSE_LOCATION,
                Manifest.permission.ACCESS_FINE_LOCATION}, COARSE_PERMISSION);
    }

    private long age(Location fix) {
        return fix == null ? Long.MAX_VALUE : Math.max(0, (SystemClock.elapsedRealtimeNanos() - fix.getElapsedRealtimeNanos()) / 1000000L);
    }
    private String fixIssue() {
        if (checkSelfPermission(Manifest.permission.ACCESS_FINE_LOCATION) != PackageManager.PERMISSION_GRANTED) return "缺少精确位置权限";
        return RouteLocationSource.usable(lastFix, SystemClock.elapsedRealtimeNanos())
                ? null : "等待 15 秒内、精度 50 米以内的手机定位";
    }

    private void requestUpdate(final boolean plan) {
        final long requestGeneration = generation;
        final boolean automaticReplan = plan && needReplan && route != null && !requiresPlan;
        final Location fix = new Location(lastFix);
        final AmapClient.Point target = destination;
        final String requestConfigIdentity = configIdentity;
        final int requestWaypointBase = waypointCursor;
        final List<AmapClient.Point> requestWaypoints = new ArrayList<AmapClient.Point>(
                waypoints.subList(requestWaypointBase, waypoints.size()));
        final String requestRouteName = routeName;
        busy = true; nextNetworkAttempt = SystemClock.elapsedRealtime() + 2000;
        if (plan) {
            planningWaypointCount = requestWaypoints.size();
            nextPlanAllowed = SystemClock.elapsedRealtime() + 15000;
            setState("planning", needReplan ? "已偏离路线，正在重新规划" : "正在转换手机定位坐标并规划步行路线", "");
        }
        network.execute(new Runnable() {
            @Override public void run() {
                try {
                    if (requestGeneration != generation) return;
                    final AmapClient.Point converted = api.convert(requestConfigIdentity, new AmapClient.Point(fix.getLongitude(), fix.getLatitude()));
                    if (requestGeneration != generation) return;
                    final RouteModel planned = plan ? api.walkingVia(requestConfigIdentity, converted, requestWaypoints, target,
                            new AmapClient.CancelCheck() {
                                @Override public boolean cancelled() { return requestGeneration != generation; }
                            }) : null;
                    if (requestGeneration != generation) return;
                    // Multi-segment planning can outlive its origin GPS fix. Refresh the
                    // displayed/matched position after planning; retain the real route origin.
                    Location positionFix = fix;
                    AmapClient.Point position = converted;
                    Location newer = lastFix;
                    if (planned != null && newer != null && newer.getElapsedRealtimeNanos() > fix.getElapsedRealtimeNanos()
                            && RouteLocationSource.usable(newer, SystemClock.elapsedRealtimeNanos())) {
                        positionFix = new Location(newer);
                        position = api.convert(requestConfigIdentity, new AmapClient.Point(newer.getLongitude(), newer.getLatitude()));
                    }
                    if (requestGeneration != generation) return;
                    final Location convertedSample = positionFix;
                    final AmapClient.Point mapped = position;
                    handler.post(new Runnable() {
                        @Override public void run() {
                            if (destroyed || requestGeneration != generation || !active) return;
                            busy = false;
                            if (fixIssue() != null || age(convertedSample) > MAX_FIX_AGE_MS) {
                                setState("waiting_location", "转换结果对应的手机位置已过期，等待新定位", "stale_position");
                                publish(); return;
                            }
                            if (planned != null) {
                                RouteOffer offer = new RouteOffer(planned, converted, target,
                                        requestRouteName, requestWaypoints, requestWaypointBase);
                                planned.approach = RouteApproach.fromPlan(RouteModel.distance(converted, planned.startPoint()),
                                        planned.locate(converted).offRoute, routeTolerance(fix));
                                if (automaticReplan) {
                                    offer.handoff = new WalkingRouteHandoff(convertedSample.getElapsedRealtimeNanos() / 1000000L,
                                            route.locate(mapped).arc, planned.locate(mapped).arc,
                                            planned.approach == null ? 0 : RouteModel.distance(converted, planned.startPoint()));
                                    pendingRoute = offer;
                                    needReplan = false;
                                } else {
                                    commitRoute(offer);
                                }
                            }
                            apiFailed = false; convertedFixNanos = convertedSample.getElapsedRealtimeNanos();
                            mapFix = convertedSample; mapPoint = mapped;
                            // Persistence can be slow on a busy phone. Never issue guidance or
                            // count an arrival using a position that aged out while saving.
                            if (fixIssue() != null || age(mapFix) > MAX_FIX_AGE_MS) {
                                setState("waiting_location", "位置在路线保存期间已过期，等待新的定位转换", "stale_position");
                                publish(); return;
                            }
                            updateProgress();
                            publish();
                        }
                    });
                } catch (final AmapClient.Failure failure) {
                    handler.post(new Runnable() {
                        @Override public void run() {
                            if (destroyed || requestGeneration != generation || !active) return;
                            busy = false; apiFailed = true; nextNetworkAttempt = SystemClock.elapsedRealtime() + 5000;
                            setState("error", failure.getMessage(), failure.code); publish();
                        }
                    });
                }
            }
        });
    }

    private void commitRoute(RouteOffer offer) {
        // Called on the main thread only. The externally visible ID, geometry and lookup cursor
        // change together before the next publication. Unconfirmed candidates never enter history.
        try {
            if (routeStore == null) throw new java.io.IOException("Store unavailable");
            adoptRouteMetadata(routeStore.save(offer.name, offer.origin, offer.target, offer.waypoints, offer.model));
        } catch (Exception failedSave) {
            routeSaved = false; routeId = routeVersion = ""; routeName = offer.name;
            storageNotice = "完整路线已生成，但历史保存失败；当前指引未保存";
        }
        route = offer.model;
        committedPlanningOrigin = offer.origin;
        confirmedRoad = null;
        routeWaypointBase = offer.waypointBase;
        requiresPlan = false; previewOnly = false; needReplan = false;
        pendingRoute = null;
    }

    private boolean resolvePendingRoute(RouteModel.Progress current, long fixMs) {
        RouteOffer offer = pendingRoute;
        RouteModel.Progress candidate = offer.model.locate(mapPoint);
        offer.handoff.observeProvider(mapFix.getProvider());
        WalkingRouteHandoff.Decision decision = offer.handoff.compare(fixMs, mapFix.getAccuracy(),
                route.match.arc, current.arc, current.offRoute, candidate.arc, candidate.offRoute,
                RouteModel.distance(mapPoint, offer.origin), RouteModel.distance(mapPoint, offer.model.startPoint()));
        if (decision == WalkingRouteHandoff.Decision.SWITCH) {
            commitRoute(offer);
            return true;
        }
        if (decision == WalkingRouteHandoff.Decision.KEEP) {
            pendingRoute = null; needReplan = false;
            return true;
        }
        if (decision == WalkingRouteHandoff.Decision.REPLAN) {
            // Keep suppressing old guidance while the network request is throttled or running.
            needReplan = true;
        }
        progress = null;
        setState("planning", "正在通过连续定位确认改用新的步行路线", "confirming_reroute");
        return false;
    }

    private static double routeTolerance(Location fix) { return Math.max(25, fix.getAccuracy() * 1.5); }

    private boolean canHoldRoad() {
        return confirmedRoad != null && confirmedRoad.route == route && WalkingRouteMatch.canHoldGuidance(
                SystemClock.elapsedRealtime(), confirmedRoad.fix.getElapsedRealtimeNanos() / 1000000L);
    }

    private void updateProgress() {
        if (route == null || mapPoint == null) return;
        RouteModel.Progress candidate = route.locate(mapPoint);
        double threshold = routeTolerance(mapFix);
        long fixMs = mapFix.getElapsedRealtimeNanos() / 1000000L;
        if (pendingRoute != null) {
            if (!resolvePendingRoute(candidate, fixMs)) return;
            candidate = route.locate(mapPoint);
            if (fixIssue() != null || age(mapFix) > MAX_FIX_AGE_MS) {
                setState("waiting_location", "等待切换路线后的有效定位", "stale_position");
                return;
            }
        }
        if (route.approach != null) {
            AmapClient.Point start = route.startPoint();
            if (route.approach.update(RouteModel.distance(mapPoint, start),
                    RouteApproach.bearing(mapPoint.lon, mapPoint.lat, start.lon, start.lat), candidate.offRoute, threshold,
                    mapFix.getAccuracy(), fixMs)) {
                // No AMap road step or turn has been reached while approaching the polyline.
                needReplan = false; route.match.arrival.reset(); progress = candidate;
                setState("navigating", "正在接入高德步行路线起点", "");
                return;
            }
            route.approach = null;
        }
        route.match.observeProvider(mapFix.getProvider());
        WalkingRouteMatch.Deviation deviation = route.match.deviation(
                candidate.offRoute, candidate.arc, mapFix.getAccuracy(), fixMs);
        if (deviation != WalkingRouteMatch.Deviation.ON_ROUTE) {
            route.match.arrival.reset();
            needReplan = deviation == WalkingRouteMatch.Deviation.OFF_ROUTE;
            if (needReplan) {
                confirmedRoad = null; progress = null;
                String detail = route.match.behind(candidate.arc, mapFix.getAccuracy())
                        ? "当前位置明显退离路线进度，等待重新规划"
                        : String.format(Locale.CHINA, "偏离路线约 %.0f 米，等待重新规划", candidate.offRoute);
                setState("off_route", detail, "off_route_confirmed");
            } else if (canHoldRoad()) {
                progress = confirmedRoad.progress;
                setState("navigating", "定位波动，沿用已确认指引", "guidance_held");
            } else {
                progress = null;
                setState("waiting_location", "定位波动，正在确认是否偏离路线", "checking_deviation");
            }
            return;
        }
        needReplan = false;
        progress = route.advance(candidate, mapFix.getAccuracy(), fixMs);
        confirmedRoad = new ConfirmedRoad(route, mapFix, mapPoint, progress);
        for (int i = 0; i < route.waypointEnds.size(); i++) {
            if (route.match.arc < route.waypointEnds.get(i)) break;
            waypointCursor = Math.min(waypoints.size(), Math.max(waypointCursor, routeWaypointBase + i + 1));
        }
        double toDestination = RouteModel.distance(mapPoint, destination);
        if (route.match.arrived(mapFix.getAccuracy(), toDestination, progress.remaining, fixMs)) {
            active = false;
            routeLocation.stop();
            setState("arrived", "已到达目的地附近（手机定位估计，请核对现场）", "");
        } else setState("navigating", storageNotice.isEmpty() ? "导航更新中" : storageNotice, "");
    }

    private List<AmapClient.Point> readWaypoints() throws Exception {
        String text = waypointInput.getText().toString().trim();
        if (text.length() > 16384) throw new IllegalArgumentException("Too many waypoint characters");
        JSONArray values = new JSONArray();
        if (!text.isEmpty()) {
            for (String line : text.split("\\r?\\n")) {
                if (line.trim().isEmpty()) continue;
                String[] pair = line.trim().split(",", -1);
                if (pair.length != 2) throw new IllegalArgumentException("Invalid waypoint line");
                values.put(new JSONArray().put(Double.parseDouble(pair[0].trim())).put(Double.parseDouble(pair[1].trim())));
            }
        }
        return RouteStore.parseWaypoints(values);
    }

    private void setWaypointText(List<AmapClient.Point> points) {
        StringBuilder text = new StringBuilder();
        for (AmapClient.Point point : points) {
            if (text.length() > 0) text.append('\n');
            text.append(Double.toString(point.lon)).append(',').append(Double.toString(point.lat));
        }
        waypointInput.setText(text.toString());
    }

    private void adoptRouteMetadata(JSONObject record) throws JSONException {
        routeId = record.getString("route_id");
        routeVersion = record.getString("route_version");
        routeName = record.getString("name");
        routeSaved = true; storageNotice = "";
    }

    private void toast(String text) { Toast.makeText(this, text, Toast.LENGTH_LONG).show(); }

    private void showRouteHistory() {
        try {
            if (routeStore == null) throw new java.io.IOException("Store unavailable");
            final JSONArray records = routeStore.list();
            if (records.length() == 0) { toast("还没有保存的路线；完整规划成功后会自动保存"); return; }
            String[] labels = new String[records.length()];
            SimpleDateFormat date = new SimpleDateFormat("MM-dd HH:mm", Locale.CHINA);
            for (int i = 0; i < records.length(); i++) {
                JSONObject record = records.getJSONObject(i);
                labels[i] = record.optString("name", "步行路线")
                        + String.format(Locale.CHINA, " · %.0f m · %.1f 分钟\n", record.optDouble("distance_m", 0), record.optDouble("duration_s", 0) / 60)
                        + date.format(new Date(record.optLong("created_at_unix_ms", 0)));
            }
            new AlertDialog.Builder(this).setTitle("手机已保存路线（加载仅预览）")
                    .setItems(labels, new DialogInterface.OnClickListener() {
                        @Override public void onClick(DialogInterface dialog, int index) {
                            JSONObject record = records.optJSONObject(index);
                            if (record == null) return;
                            final String id = record.optString("route_id", "");
                            new AlertDialog.Builder(NavigationActivity.this).setTitle(record.optString("name", "路线"))
                                    .setItems(new String[]{"预览并加载目的地 / 途经点", "删除这条历史路线"}, new DialogInterface.OnClickListener() {
                                        @Override public void onClick(DialogInterface choice, int action) {
                                            try {
                                                if (action == 0) loadRoutePreview(id);
                                                else {
                                                    new AlertDialog.Builder(NavigationActivity.this).setTitle("删除历史路线？")
                                                            .setMessage("删除保存的副本；正在使用的内存指引可继续。")
                                                            .setPositiveButton("删除", new DialogInterface.OnClickListener() {
                                                                @Override public void onClick(DialogInterface confirm, int which) {
                                                                    try { deleteStoredRoute(id); toast("已删除历史路线"); }
                                                                    catch (Exception failure) { toast("删除失败，原路线保持不变"); }
                                                                }
                                                            }).setNegativeButton("取消", null).show();
                                                }
                                            } catch (Exception failure) { toast("路线加载失败，原导航保持不变"); }
                                        }
                                    }).setNegativeButton("返回", null).show();
                        }
                    }).setNegativeButton("关闭", null).show();
        } catch (Exception failure) { toast("手机路线历史不可用，请稍后重试"); }
    }

    private void loadRoutePreview(String id) throws Exception {
        if (routeStore == null) throw new java.io.IOException("Store unavailable");
        // Validate everything before changing the currently running session.
        JSONObject record = routeStore.load(id);
        RouteModel model = RouteStore.model(record);
        JSONArray target = record.getJSONArray("destination");
        AmapClient.Point loadedDestination = new AmapClient.Point(target.getDouble(0), target.getDouble(1));
        List<AmapClient.Point> loadedWaypoints = RouteStore.parseWaypoints(record.getJSONArray("waypoints"));
        JSONArray savedOrigin = record.getJSONArray("origin");
        AmapClient.Point loadedOrigin = new AmapClient.Point(savedOrigin.getDouble(0), savedOrigin.getDouble(1));
        String loadedName = record.getString("name");
        record.getString("route_id"); record.getString("route_version");
        stopNavigation("idle", "已加载历史路线预览；点开始后从当前有效定位重新规划");
        destination = loadedDestination; destinationLabel = loadedName;
        waypoints = loadedWaypoints; waypointCursor = routeWaypointBase = 0;
        adoptLegacyTarget(waypoints);
        planningWaypointCount = waypoints.size();
        route = model; progress = null; mapPoint = null; mapFix = null; lastFix = null;
        committedPlanningOrigin = loadedOrigin;
        requiresPlan = false; previewOnly = true;
        longitude.setText(Double.toString(destination.lon));
        latitude.setText(Double.toString(destination.lat));
        destinationName.setText(loadedName); routeNameInput.setText(loadedName); setWaypointText(waypoints);
        adoptRouteMetadata(record); publish();
    }

    /** Carry the existing phone route over an explicitly requested APK upgrade. */
    private void resumeAfterUpdate(JSONObject previous) {
        try {
            String stateBefore = previous.getString("state");
            boolean reconfirm = previous.optBoolean("route_change_pending");
            if (!previous.optBoolean("route_saved") || !("waiting_location".equals(stateBefore)
                    || "navigating".equals(stateBefore) || "off_route".equals(stateBefore)
                    || ("planning".equals(stateBefore) && reconfirm))) return;
            String id = previous.getString("route_id");
            JSONObject record = routeStore.load(id);
            if (!record.getString("route_version").equals(previous.getString("route_version"))) return;
            loadRoutePreview(id);
            sessionId = previous.getString("session_id");
            targetRequestId = previous.optString("target_request_id");
            targetUpdateStatus = previous.optString("target_update_status");
            targetWaypoints = previous.getJSONArray("target_waypoints");
            JSONObject target = previous.getJSONObject("destination");
            destinationLabel = target.getString("name");
            destinationName.setText(destinationLabel);
            if (targetRequestId.isEmpty()) adoptLegacyTarget(waypoints);
            active = true; previewOnly = false; needReplan = reconfirm;
            beginLocation(); publish();
        } catch (Exception unavailable) {
            toast("更新后未能恢复原路线，请从路线历史中选择");
        }
    }

    private void deleteStoredRoute(String id) throws Exception {
        if (routeStore == null) throw new java.io.IOException("Store unavailable");
        routeStore.delete(id);
        if (id.equals(routeId)) {
            routeSaved = false;
            storageNotice = "当前路线的历史副本已删除；内存指引仍可继续";
            if ("navigating".equals(state)) setState("navigating", storageNotice, "");
            else if ("idle".equals(state)) setState("idle", "历史副本已删除；当前仅保留临时预览", "");
            publish();
        }
    }

    private void handleRouteAction(Intent intent, String action) {
        String request = intent.getStringExtra("route_request_id");
        String id = intent.getStringExtra("route_id");
        if (request == null || !request.matches("[A-Za-z0-9_-]{1,128}")) {
            toast("路线操作缺少有效请求标识");
            routeActionResult("", "invalid", false, "invalid_request_id", null); return;
        }
        if (!"list".equals(action) && !"load".equals(action) && !"delete".equals(action) && !"import".equals(action)) {
            routeActionResult(request, "invalid", false, "unknown_route_action", null); return;
        }
        try {
            if (routeStore == null) throw new java.io.IOException("Store unavailable");
            if (("load".equals(action) || "delete".equals(action))
                    && (id == null || !id.matches("[A-Za-z0-9_-]{1,100}")))
                throw new IllegalArgumentException("Invalid route id");
            if ("list".equals(action)) {
                routeStore.list(); showRouteHistory();
                routeActionResult(request, action, true, null, null);
            } else if ("load".equals(action)) {
                loadRoutePreview(id); routeActionResult(request, action, true, null, id);
            } else if ("delete".equals(action)) {
                deleteStoredRoute(id); routeActionResult(request, action, true, null, id);
            } else {
                String raw = readBounded(new File(getFilesDir(), "route_import.json"), 8 * 1024 * 1024);
                JSONObject imported = new JSONObject(raw);
                if (!request.equals(imported.optString("_import_request_id", ""))) {
                    routeActionResult(request, action, false, "import_request_mismatch", null); return;
                }
                imported.remove("_import_request_id");
                String importName = intent.getStringExtra("route_import_name");
                JSONObject saved = routeStore.importRoute(imported, importName == null ? "" : importName);
                String importedId = saved.getString("route_id");
                toast("完整路线已导入手机历史；不会自动开始导航");
                routeActionResult(request, action, true, null, importedId);
            }
        } catch (Exception failure) {
            // Exception messages can contain imported text, filenames or credentials.
            // Keep the acknowledgement fixed and do not mutate the active navigation.
            toast("路线操作失败，现有导航和有效历史保持不变");
            routeActionResult(request, action, false, "route_action_failed", null);
        }
    }

    private static String readBounded(File path, int limit) throws java.io.IOException {
        if (path.length() <= 0 || path.length() > limit) throw new java.io.IOException("Invalid input size");
        FileInputStream input = new FileInputStream(path);
        ByteArrayOutputStream bytes = new ByteArrayOutputStream();
        try {
            byte[] buffer = new byte[8192]; int n;
            while ((n = input.read(buffer)) != -1) {
                if (bytes.size() + n > limit) throw new java.io.IOException("Input too large");
                bytes.write(buffer, 0, n);
            }
        } finally { input.close(); }
        return bytes.toString("UTF-8");
    }

    private void routeActionResult(String request, String action, boolean ok, String error, String id) {
        try {
            JSONObject result = new JSONObject().put("request_id", request).put("action", action).put("ok", ok);
            if (error != null) result.put("error", error);
            if (id != null) result.put("route_id", id);
            final String json = result.toString();
            writer.execute(new Runnable() {
                @Override public void run() {
                    try { writeAtomic(new File(getFilesDir(), "route_action_result.json"), json); }
                    catch (Exception failedWrite) {
                        handler.post(new Runnable() {
                            @Override public void run() { if (!destroyed) toast("路线操作回执写入失败，请在电脑上重试"); }
                        });
                    }
                }
            });
        } catch (Exception failure) { toast("路线操作回执不可用"); }
    }

    private void searchDestination() { searchDestination(null); }

    private void searchDestination(final String requestedSession) {
        loadKey();
        if (configIdentity.isEmpty()) { setState("api_key_missing", "请先配置高德 Web 端 Key 和安全密钥", "api_key_missing"); publish(); return; }
        final String keywords = destinationName.getText().toString().trim();
        final String area = city.getText().toString().trim();
        if (keywords.isEmpty()) { setState("error", "请先输入目的地名称", "destination_required"); publish(); return; }
        stopNavigation("planning", "正在搜索，请从结果中选择目的地");
        final long requestGeneration = generation; final String requestConfigIdentity = configIdentity;
        network.execute(new Runnable() {
            @Override public void run() {
                try {
                    if (requestGeneration != generation) return;
                    final List<AmapClient.Poi> results = api.search(requestConfigIdentity, keywords, area);
                    handler.post(new Runnable() {
                        @Override public void run() {
                            if (destroyed || requestGeneration != generation) return;
                            if (results.isEmpty()) { setState("error", "未找到带坐标的地点，请补充城市或更具体的名称", "no_poi"); publish(); return; }
                            String[] labels = new String[results.size()];
                            for (int i = 0; i < results.size(); i++) labels[i] = results.get(i).name + "\n" + results.get(i).address + "\n" + results.get(i).point.wire();
                            setState("idle", "请选择并确认目的地", ""); publish();
                            new AlertDialog.Builder(NavigationActivity.this).setTitle("确认目的地（GCJ02）")
                                    .setItems(labels, new DialogInterface.OnClickListener() {
                                        @Override public void onClick(DialogInterface dialog, int index) {
                                            if (destroyed || requestGeneration != generation) return;
                                            AmapClient.Poi selected = results.get(index);
                                            destinationName.setText(selected.name);
                                            longitude.setText(String.format(Locale.US, "%.6f", selected.point.lon));
                                            latitude.setText(String.format(Locale.US, "%.6f", selected.point.lat));
                                            startFromUi(requestedSession);
                                        }
                                    }).setNegativeButton("取消", null).show();
                        }
                    });
                } catch (final AmapClient.Failure failure) {
                    handler.post(new Runnable() {
                        @Override public void run() {
                            if (destroyed || requestGeneration != generation) return;
                            setState("error", failure.getMessage(), failure.code); publish();
                        }
                    });
                }
            }
        });
    }

    private void removeLocation() {
        if (manager != null && listening) {
            try { manager.removeUpdates(listener); } catch (Exception ignored) { }
        }
        listening = false;
    }
    private void stopNavigation(String nextState, String text) {
        generation++; pendingRoute = null; confirmedRoad = null; active = false; busy = false; needReplan = false; apiFailed = false;
        routeLocation.stop();
        requiresPlan = false; previewOnly = route != null;
        progress = null; setState(nextState, text, ""); publish();
    }
    private void setState(String nextState, String text, String code) {
        state = nextState; message = text; errorCode = code;
    }

    private JSONObject snapshot(Location mapFix, AmapClient.Point mapPoint, boolean held) throws JSONException {
        RouteModel.Progress progress = this.progress;
        JSONObject value = new JSONObject().put("schema_version", 1).put("source", "amap_web_walking")
                .put("routing_provider", "amap_jsapi")
                .put("session_id", sessionId).put("seq", ++seq).put("updated_at_unix_ms", System.currentTimeMillis())
                .put("updated_elapsed_realtime_ms", SystemClock.elapsedRealtime())
                .put("state", state).put("message", message).put("error_code", errorCode.isEmpty() ? JSONObject.NULL : errorCode);
        value.put("route_saved", routeSaved).put("planning_waypoint_count", planningWaypointCount);
        value.put("route_change_pending", pendingRoute != null || needReplan);
        value.put("map_view_ready", phoneMapView != null && phoneMapView.snapshotReady())
                .put("map_capture_supported", phoneMapView != null && phoneMapView.snapshotCaptureSupported())
                .put("map_view_visible", phoneMapView != null && phoneMapView.snapshotVisible())
                .put("map_view_generation", phoneMapView == null ? 0 : phoneMapView.snapshotMapGeneration())
                .put("map_route_generation", phoneMapView == null ? 0 : phoneMapView.snapshotRouteGeneration())
                .put("map_viewport", phoneMapView == null ? JSONObject.NULL : phoneMapView.snapshotViewport());
        value.put("coarse_location", coarseSnapshot == null ? JSONObject.NULL : coarseSnapshot);
        AmapClient.Point routeOrigin = route == null || route.steps.isEmpty() || route.steps.get(0).points.isEmpty()
                ? null : route.steps.get(0).points.get(0);
        value.put("compass", compass.snapshot(held || lastFix == null ? mapFix : lastFix, routeOrigin));
        value.put("target_request_id", targetRequestId).put("target_waypoints", targetWaypoints);
        if (!targetUpdateStatus.isEmpty()) value.put("target_update_status", targetUpdateStatus);
        if (!routeId.isEmpty()) value.put("route_id", routeId);
        if (!routeVersion.isEmpty()) value.put("route_version", routeVersion);
        if (!routeName.isEmpty()) value.put("route_name", routeName);
        JSONObject raw = null;
        // Pair guidance and its GCJ02 position with the exact WGS84 fix that was converted.
        Location sample = mapFix != null && ("navigating".equals(state) || "arrived".equals(state)) ? mapFix : lastFix;
        if (sample != null) {
            raw = new AmapClient.Point(sample.getLongitude(), sample.getLatitude()).json("wgs84")
                    .put("accuracy_m", sample.hasAccuracy() && RouteModel.finite(sample.getAccuracy()) ? sample.getAccuracy() : JSONObject.NULL)
                    .put("provider", sample.getProvider()).put("age_ms", age(sample)).put("is_mock", sample.isFromMockProvider());
        }
        value.put("location", raw == null ? JSONObject.NULL : raw);
        value.put("map_location", mapPoint == null || mapFix == null ? JSONObject.NULL : mapPoint.json("gcj02")
                .put("age_ms", age(mapFix)).put("provider", mapFix.getProvider())
                .put("accuracy_m", mapFix.hasAccuracy() && RouteModel.finite(mapFix.getAccuracy())
                        ? mapFix.getAccuracy() : JSONObject.NULL));
        value.put("destination", destination == null ? JSONObject.NULL : destination.json("gcj02").put("name", destinationLabel));
        JSONObject guidance = null;
        if (!previewOnly && !requiresPlan && progress != null && route != null && mapFix != null && age(mapFix) <= MAX_FIX_AGE_MS
                && ("navigating".equals(state) || "arrived".equals(state))) {
            if (route.approach != null) {
                RouteApproach entry = route.approach;
                guidance = new JSONObject().put("phase", "approaching_route")
                        .put("entry_bearing_deg", entry.bearing).put("entry_distance_m", entry.distance)
                        .put("instruction", entry.instruction()).put("road", "").put("action", "").put("assistant_action", "")
                        .put("step_index", JSONObject.NULL).put("step_count", route.steps.size())
                        .put("remaining_distance_m", JSONObject.NULL).put("remaining_duration_s", JSONObject.NULL)
                        .put("distance_to_next_turn_m", JSONObject.NULL)
                        .put("distance_to_destination_m", Math.round(RouteModel.distance(mapPoint, destination)))
                        .put("off_route_distance_m", Math.round(progress.offRoute)).put("next_waypoint", route.startPoint().json("gcj02"));
            } else {
                RouteModel.Step step = route.steps.get(progress.step);
                guidance = new JSONObject().put("instruction", step.instruction).put("road", step.road)
                    .put("action", step.action).put("assistant_action", step.assistant)
                    .put("step_index", progress.step).put("step_count", route.steps.size())
                    .put("remaining_distance_m", Math.round(progress.remaining)).put("remaining_duration_s", Math.round(progress.duration))
                    .put("distance_to_next_turn_m", Math.round(progress.nextTurn))
                    .put("distance_to_destination_m", Math.round(RouteModel.distance(mapPoint, destination)))
                    .put("off_route_distance_m", Math.round(progress.offRoute)).put("next_waypoint", progress.waypoint.json("gcj02"));
                if (progress.step + 1 < route.steps.size()) {
                    RouteModel.Step next = route.steps.get(progress.step + 1);
                    guidance.put("next_step_index", progress.step + 1).put("next_step_instruction", next.instruction);
                    Double bearing = next.departureBearing();
                    if (bearing != null) guidance.put("next_step_bearing_deg", bearing);
                }
            }
        }
        value.put("navigation", guidance == null ? JSONObject.NULL : guidance); return value;
    }

    private void updateCoarseUi() {
        if (coarseStatusView == null) return;
        if (coarseSnapshot == null) {
            coarseStatusView.setText("粗定位模块暂不可用；不影响步行导航"); return;
        }
        boolean enabled = Boolean.TRUE.equals(coarseSnapshot.opt("enabled"));
        updatingCoarseUi = true;
        try { coarseEnabled.setChecked(enabled); }
        finally { updatingCoarseUi = false; }
        String provider = coarseSnapshot.optString("provider_id", "unknown");
        String coarseState = coarseSnapshot.optString("state", "error");
        String label = "ready".equals(coarseState) ? "可作视觉参考"
                : "disabled".equals(coarseState) ? "已关闭"
                : "waiting_location".equals(coarseState) ? "等待位置"
                : "poor_accuracy".equals(coarseState) ? "误差过大，暂不可用"
                : "stale_location".equals(coarseState) ? "位置已过期"
                : "permission_denied".equals(coarseState) ? "缺少定位权限"
                : "provider_unavailable".equals(coarseState) ? "提供方当前不可用"
                : "unsupported_provider".equals(coarseState) ? "未知 / 未注册的提供方"
                : "模块错误，暂不可用";
        StringBuilder text = new StringBuilder("粗定位：").append(label).append(" · 提供方 ").append(provider);
        JSONObject location = coarseSnapshot.optJSONObject("location");
        if (location != null) {
            double accuracy = location.optDouble("accuracy_m", Double.NaN);
            double ageMs = location.optDouble("age_ms", Double.NaN);
            if (RouteModel.finite(accuracy) && accuracy > 0) text.append(String.format(Locale.CHINA, "\n估计误差 ±%.0f m", accuracy));
            if (RouteModel.finite(ageMs) && ageMs >= 0) text.append(String.format(Locale.CHINA, " · 年龄 %.1f s", ageMs / 1000));
        } else text.append("\n误差 / 年龄：暂无可用位置");
        JSONObject reference = coarseSnapshot.optJSONObject("target_reference");
        if (enabled && Boolean.TRUE.equals(coarseSnapshot.opt("usable_for_visual_context")) && reference != null) {
            double distance = reference.optDouble("distance_m", Double.NaN);
            if (RouteModel.finite(distance) && distance >= 0) text.append(String.format(Locale.CHINA, "\n目标约距 %.0f m", distance));
            String direction = reference.optString("geographic_direction", "");
            double bearing = reference.optDouble("geographic_bearing_deg", Double.NaN);
            if (Boolean.TRUE.equals(reference.opt("bearing_reliable")) && direction.matches("N|NE|E|SE|S|SW|W|NW")
                    && RouteModel.finite(bearing) && bearing >= 0 && bearing < 360)
                text.append(String.format(Locale.CHINA, " · 地理方位 %s（%.0f°）", direction, bearing));
            else text.append(" · 方位不可靠，暂不显示方向");
        } else if (enabled && destination != null) text.append("\n目标方位尚不可用");
        text.append("\n仅位置参考；不提供朝向或机器人相对左右指引。");
        coarseStatusView.setText(text.toString());
    }

    private void publish() {
        if (statusView == null) return;
        try { coarseSnapshot = coarseModule == null ? null : coarseModule.snapshot(destination, destinationLabel); }
        catch (Exception failure) { coarseSnapshot = null; }
        updateCoarseUi();
        if ("guidance_held".equals(errorCode) && !canHoldRoad())
            setState("waiting_location", "定位仍在核对，上次确认的路段指引已过期", "checking_deviation");
        boolean held = "guidance_held".equals(errorCode);
        // One paired sample is used for the map marker, its uncertainty and the published JSON.
        Location shownFix = held ? confirmedRoad.fix : mapFix;
        AmapClient.Point shownPoint = held ? confirmedRoad.point : mapPoint;
        String heldNotice = held ? String.format(Locale.CHINA, "\n沿用上次确认的位置与路段（%.1f秒前）", age(shownFix) / 1000.0) : "";
        String status = state + " · " + message + heldNotice;
        status += "\n" + gpsStatusText();
        if (!routeName.isEmpty()) status += "\n路线：" + routeName + (routeSaved ? " · 已保存" : " · 未保存");
        statusView.setText(status);
        boolean showGuidance = progress != null && route != null && "navigating".equals(state);
        if (showGuidance && route.approach != null) guidanceView.setText(route.approach.instruction());
        else if (showGuidance) guidanceView.setText(String.format(Locale.CHINA, "%s\n距下一步约 %.0f m · 剩余 %.0f m · 预计 %.1f 分钟",
                route.steps.get(progress.step).instruction, progress.nextTurn, progress.remaining, progress.duration / 60));
        else if (previewOnly && route != null) guidanceView.setText(String.format(Locale.CHINA,
                "历史 / 已停止路线预览\n约 %.0f m · 预计 %.1f 分钟\n点“开始导航”后，从当前手机定位重新规划。", route.distance, route.duration / 60));
        else guidanceView.setText("arrived".equals(state) ? "已到达目的地附近" : "当前无有效导航指引");
        RouteModel displayedRoute = requiresPlan ? null : route;
        AmapClient.Point displayedCurrent = previewOnly || shownFix == null || age(shownFix) > MAX_FIX_AGE_MS ? null : shownPoint;
        List<AmapClient.Point> displayedWaypoints = waypoints.subList(Math.min(waypointCursor, waypoints.size()), waypoints.size());
        routeView.update(displayedRoute, displayedCurrent, destination, displayedWaypoints, previewOnly);
        if (phoneMapView != null) phoneMapView.update(displayedRoute, displayedCurrent, destination,
                displayedWaypoints, previewOnly, displayedRoute == null ? null : committedPlanningOrigin,
                displayedCurrent == null ? null : shownFix);
        if (phoneMapView != null) phoneMapView.updateCoarse(coarseSnapshot);
        if (mapNavigationStatus != null) {
            String description;
            if (configIdentity.isEmpty()) description = "请先配置 Web 端 Key 和安全密钥；尚无有效步行导航。";
            else if (showGuidance && displayedCurrent != null && route.approach != null)
                description = route.approach.instruction();
            else if (showGuidance && displayedCurrent != null) {
                String prefix = "步行导航（" + mapFix.getProvider() + "）· ";
                int available = mapNavigationStatus.getWidth() - mapNavigationStatus.getPaddingLeft() - mapNavigationStatus.getPaddingRight();
                CharSequence instruction = TextUtils.ellipsize(route.steps.get(progress.step).instruction,
                        mapNavigationStatus.getPaint(), Math.max(1, available - mapNavigationStatus.getPaint().measureText(prefix)),
                        TextUtils.TruncateAt.END);
                description = String.format(Locale.CHINA, prefix + "%s\n距下一步约 %.0f m · 剩余 %.0f m · 预计 %.1f 分钟",
                        instruction, progress.nextTurn, progress.remaining, progress.duration / 60);
            }
            else if (previewOnly && displayedRoute != null)
                description = "路线仅供预览，未开始导航；地图中心不是当前位置。";
            else if ("arrived".equals(state)) description = "已到达目的地附近（手机定位估计，请核对现场）；地图浏览不会再次启动导航。";
            else if (active) description = "暂无有效步行路线：" + message;
            else description = "仅浏览道路地图：尚无有效步行导航，默认中心不是当前位置。";
            if (!roadMapMode) description = "路线示意（没有道路底图）。\n" + description;
            mapNavigationStatus.setText(description + heldNotice + "\n" + gpsStatusText());
        }
        publishGpsSnapshot();
        try {
            final JSONObject navigationSnapshot = snapshot(shownFix, shownPoint, held);
            final String json = navigationSnapshot.toString();
            writer.execute(new Runnable() {
                @Override public void run() {
                    try { writeAtomic(new File(getFilesDir(), "navigation.json"), json); }
                    catch (Exception e) {
                        handler.post(new Runnable() {
                            @Override public void run() { if (!destroyed) statusView.setText("导航状态写入失败；机器人暂不能读取"); }
                        });
                    }
                }
            });
            if (phoneMapView != null) phoneMapView.publishSnapshot(navigationSnapshot, writer);
        } catch (Exception e) { statusView.setText("导航状态编码失败"); }
    }

    private JSONObject gpsSnapshot() throws JSONException { return locationSnapshot(gpsProviderMode); }

    private JSONObject locationSnapshot(String mode) throws JSONException {
        long nowNanos = SystemClock.elapsedRealtimeNanos();
        boolean permitted = checkSelfPermission(Manifest.permission.ACCESS_FINE_LOCATION) == PackageManager.PERMISSION_GRANTED;
        boolean enabled = false;
        try { enabled = manager != null && manager.isProviderEnabled(LocationManager.GPS_PROVIDER); }
        catch (Exception ignored) { }
        Location sample = gpsFix;
        String gpsStatus = sampleStatus("gps", permitted, enabled, listening && !destroyed, sample, nowNanos);
        boolean streamActive = listening && !destroyed;
        if ("network".equals(mode) || "auto".equals(mode) && !"ok".equals(gpsStatus)) {
            sample = coarseModule == null ? null : coarseModule.latestRawNetworkLocation();
            boolean networkPermitted = permitted || checkSelfPermission(Manifest.permission.ACCESS_COARSE_LOCATION) == PackageManager.PERMISSION_GRANTED;
            boolean networkEnabled = false;
            try { networkEnabled = manager != null && manager.isProviderEnabled(LocationManager.NETWORK_PROVIDER); }
            catch (Exception ignored) { }
            boolean networkStream = !destroyed && coarseModule != null && coarseModule.rawStreamActive();
            streamActive = "auto".equals(mode) ? streamActive || networkStream : networkStream;
            gpsStatus = sampleStatus("network", networkPermitted, networkEnabled, networkStream, sample, nowNanos);
        }
        JSONObject result = new JSONObject().put("schema_version", 1)
                .put("source", "phone_navigation_location").put("request_id", gpsRequestId)
                .put("provider_mode", mode).put("status", gpsStatus).put("stream_active", streamActive)
                .put("updated_at_unix_ms", System.currentTimeMillis())
                .put("updated_elapsed_realtime_ms", nowNanos / 1000000L)
                .put("gps_provider_enabled", enabled).put("is_fresh", "ok".equals(gpsStatus));
        if ("ok".equals(gpsStatus)) {
            result.put("provider", sample.getProvider()).put("coordinate_system", "wgs84")
                    .put("latitude", sample.getLatitude()).put("longitude", sample.getLongitude())
                    .put("time_unix_ms", sample.getTime()).put("elapsed_realtime_nanos", sample.getElapsedRealtimeNanos())
                    .put("age_seconds", (nowNanos - sample.getElapsedRealtimeNanos()) / 1e9)
                    .put("is_mock", false).put("target_accuracy_m", gpsTargetAccuracy)
                    .put("target_accuracy_met", sample.hasAccuracy() && sample.getAccuracy() <= gpsTargetAccuracy)
                    .put("accuracy_m", sample.hasAccuracy() && RouteModel.finite(sample.getAccuracy())
                            ? sample.getAccuracy() : JSONObject.NULL);
            if (sample.hasAltitude() && RouteModel.finite(sample.getAltitude())) result.put("altitude_m", sample.getAltitude());
            if (sample.hasSpeed() && RouteModel.finite(sample.getSpeed())) result.put("speed_mps", sample.getSpeed());
        } else result.put("message", "no_fix".equals(gpsStatus) ? "Waiting for a fresh " + mode + " location" : gpsStatus);
        return result;
    }

    private String sampleStatus(String expectedProvider, boolean permitted, boolean enabled, boolean subscribed, Location sample, long nowNanos) {
        return GpsStreamPolicy.statusForProvider(expectedProvider, permitted, enabled, subscribed,
                sample == null ? null : sample.getProvider(), sample == null ? 0 : sample.getTime(),
                sample == null ? 0 : sample.getElapsedRealtimeNanos(), nowNanos,
                sample == null ? Double.NaN : sample.getLatitude(), sample == null ? Double.NaN : sample.getLongitude(),
                sample != null && sample.isFromMockProvider());
    }

    private String gpsStatusText() {
        try {
            JSONObject gps = locationSnapshot("gps");
            if ("ok".equals(gps.optString("status")))
                return String.format(Locale.CHINA, "GPS 有效 · 精度 %.0f m · %.1f 秒前", gps.optDouble("accuracy_m"), gps.optDouble("age_seconds"));
            if ("permission_denied".equals(gps.optString("status"))) return "GPS 无信号：请授予精确位置权限";
            if ("provider_disabled".equals(gps.optString("status"))) return "GPS 无信号：系统定位已关闭";
            return "GPS 暂无有效信号；地图与定位保持运行";
        } catch (JSONException ignored) { return "GPS 状态暂不可用"; }
    }

    private void publishGpsSnapshot() {
        try {
            final String value = gpsSnapshot().toString();
            writer.execute(new Runnable() {
                @Override public void run() {
                    try { writeAtomic(new File(getFilesDir(), "location.json"), value); }
                    catch (Exception ignored) { }
                }
            });
        } catch (Exception ignored) { }
    }

    private static void writeAtomic(File path, String json) throws java.io.IOException {
        // AtomicFile on older Android versions writes its base file in-place.
        // ADB readers use plain cat, so publish a fully written sibling via rename instead.
        File temp = new File(path.getParentFile(), path.getName() + ".tmp");
        FileOutputStream stream = new FileOutputStream(temp);
        try { stream.write(json.getBytes("UTF-8")); stream.getFD().sync(); }
        finally { stream.close(); }
        if (!temp.renameTo(path)) {
            temp.delete();
            throw new java.io.IOException("Could not publish private JSON");
        }
    }

    @Override protected void onDestroy() {
        if (!destroyed) { stopNavigation("stopped", "导航页面已关闭"); destroyed = true; }
        if (coarseModule != null) coarseModule.destroy();
        if (compass != null) compass.close();
        handler.removeCallbacksAndMessages(null); removeLocation(); publishGpsSnapshot();
        network.shutdownNow(); mapControls.shutdownNow(); writer.shutdown();
        if (phoneMapView != null) phoneMapView.destroy();
        super.onDestroy();
    }
}
