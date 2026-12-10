package org.robotworkspace.phonegps;

import android.hardware.GeomagneticField;
import android.hardware.Sensor;
import android.hardware.SensorEvent;
import android.hardware.SensorEventListener;
import android.hardware.SensorManager;
import android.location.Location;
import org.json.JSONException;
import org.json.JSONObject;

/** Samples on the activity looper. The existing 1 Hz route snapshot carries the latest sample. */
final class PhoneCompass implements SensorEventListener {
    private final SensorManager manager;
    private final float[] rotation = new float[9];
    private long sampleNs;
    private int accuracy;
    private double magneticDegrees = Double.NaN;
    private double errorDegrees = Double.NaN;
    private boolean listening;

    PhoneCompass(SensorManager manager) {
        this.manager = manager;
        if (manager == null) return;
        for (int type : new int[]{Sensor.TYPE_ROTATION_VECTOR, Sensor.TYPE_GEOMAGNETIC_ROTATION_VECTOR}) {
            Sensor sensor = manager.getDefaultSensor(type);
            if (sensor != null && manager.registerListener(this, sensor, SensorManager.SENSOR_DELAY_UI)) {
                listening = true;
                break;
            }
        }
    }

    @Override public void onSensorChanged(SensorEvent event) {
        if (event.timestamp <= sampleNs || event.values.length < 3) return;
        SensorManager.getRotationMatrixFromVector(rotation, event.values);
        magneticDegrees = RearCameraHeading.magneticDegrees(rotation);
        sampleNs = event.timestamp;
        accuracy = event.accuracy;
        errorDegrees = event.values.length >= 5 && event.values[4] >= 0
                ? Math.toDegrees(event.values[4]) : Double.NaN;
    }

    @Override public void onAccuracyChanged(Sensor sensor, int quality) {
        accuracy = quality;
    }

    JSONObject snapshot(Location fix, AmapClient.Point routeOrigin) throws JSONException {
        JSONObject result = new JSONObject().put("axis", "rear_camera").put("accuracy", accuracy)
                .put("sample_elapsed_realtime_ms", sampleNs / 1000000L);
        String issue = !listening ? "sensor_unavailable" : sampleNs == 0 ? "waiting_sensor"
                : accuracy <= SensorManager.SENSOR_STATUS_UNRELIABLE ? "uncalibrated"
                : !RouteModel.finite(magneticDegrees) ? "camera_axis_vertical" : null;
        if (issue != null) return result.put("available", false).put("reason", issue);
        double latitude, longitude, altitude = 0;
        String source;
        if (fix != null && !fix.isFromMockProvider() && fix.hasAccuracy() && fix.getAccuracy() < 10000) {
            latitude = fix.getLatitude(); longitude = fix.getLongitude();
            if (fix.hasAltitude()) altitude = fix.getAltitude();
            source = "phone_location";
        } else if (routeOrigin != null) {
            // Kilometre-scale location suffices for declination; AMap's GCJ-02
            // offset is negligible for this use. No current satellite fix is needed.
            latitude = routeOrigin.lat; longitude = routeOrigin.lon;
            source = "walking_route_origin";
        } else {
            return result.put("available", true).put("reference", "magnetic_north")
                    .put("heading_deg", magneticDegrees);
        }
        double declination = new GeomagneticField((float)latitude, (float)longitude, (float)altitude,
                System.currentTimeMillis()).getDeclination();
        if (RouteModel.finite(errorDegrees)) result.put("heading_error_deg", errorDegrees);
        return result.put("available", true).put("reference", "true_north")
                .put("magnetic_heading_deg", magneticDegrees).put("declination_deg", declination)
                .put("declination_source", source)
                .put("heading_deg", RearCameraHeading.normalize(magneticDegrees + declination));
    }

    void close() {
        if (listening) manager.unregisterListener(this);
        listening = false;
    }
}
