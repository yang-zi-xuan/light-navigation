package org.robotworkspace.phonegps;

import android.Manifest;
import android.content.Context;
import android.content.pm.PackageManager;
import android.location.Location;
import android.location.LocationListener;
import android.location.LocationManager;
import android.os.Bundle;
import android.os.Looper;
import android.os.SystemClock;

/** Uses phone system GPS/network providers, independently of the GPS navigation listener. */
final class SystemCoarseLocationProvider implements CoarseLocationProvider {
    private final Context context;
    private final LocationManager manager;
    private Location gps, network;
    private String state = "waiting_location";
    private boolean gpsSubscribed,networkSubscribed;
    private final LocationListener listener = new LocationListener() {
        @Override public void onLocationChanged(Location value) { accept(value); }
        @Override public void onStatusChanged(String provider,int status,Bundle extras) { }
        @Override public void onProviderEnabled(String provider) { state = "waiting_location"; }
        @Override public void onProviderDisabled(String provider) { state = "provider_unavailable"; }
    };
    SystemCoarseLocationProvider(Context context) {
        this.context=context;
        manager=(LocationManager)context.getSystemService(Context.LOCATION_SERVICE);
    }
    public String id() { return "system"; }
    public void start() {
        stop();
        boolean fine=context.checkSelfPermission(Manifest.permission.ACCESS_FINE_LOCATION)==PackageManager.PERMISSION_GRANTED;
        boolean coarse=context.checkSelfPermission(Manifest.permission.ACCESS_COARSE_LOCATION)==PackageManager.PERMISSION_GRANTED;
        if (!fine&&!coarse) { state="permission_denied";return; }
        boolean subscribed=false;
        for (String provider:new String[]{LocationManager.GPS_PROVIDER,LocationManager.NETWORK_PROVIDER}) {
            if (LocationManager.GPS_PROVIDER.equals(provider)&&!fine)continue;
            try {
                if (manager!=null&&manager.isProviderEnabled(provider)) {
                    manager.requestLocationUpdates(provider,2000L,0f,listener,Looper.getMainLooper());
                    subscribed=true;
                    if(LocationManager.GPS_PROVIDER.equals(provider))gpsSubscribed=true;else networkSubscribed=true;
                    accept(manager.getLastKnownLocation(provider));
                }
            } catch (SecurityException denied) { state="permission_denied"; }
            catch (Exception unavailable) { state="provider_unavailable"; }
        }
        if (subscribed)state="waiting_location";
        else if (!"permission_denied".equals(state))state="provider_unavailable";
    }
    private void accept(Location value) {
        if (value==null||value.isFromMockProvider())return;
        long now=SystemClock.elapsedRealtime();
        if (value.getElapsedRealtimeNanos()<=0||value.getElapsedRealtimeNanos()/1000000L>now+1000)return;
        if (LocationManager.GPS_PROVIDER.equals(value.getProvider())) {
            if (gps==null||value.getElapsedRealtimeNanos()>gps.getElapsedRealtimeNanos())gps=new Location(value);
        } else if (LocationManager.NETWORK_PROVIDER.equals(value.getProvider())) {
            if (network==null||value.getElapsedRealtimeNanos()>network.getElapsedRealtimeNanos())network=new Location(value);
        }
    }
    public Location latest(long now,long maxAge,double maxAccuracy) {
        boolean fine=context.checkSelfPermission(Manifest.permission.ACCESS_FINE_LOCATION)==PackageManager.PERMISSION_GRANTED;
        boolean coarse=context.checkSelfPermission(Manifest.permission.ACCESS_COARSE_LOCATION)==PackageManager.PERMISSION_GRANTED;
        if(!fine&&!coarse){gps=null;network=null;state="permission_denied";return null;}
        try {
            boolean gpsEnabled=fine&&manager!=null&&manager.isProviderEnabled(LocationManager.GPS_PROVIDER);
            boolean networkEnabled=manager!=null&&manager.isProviderEnabled(LocationManager.NETWORK_PROVIDER);
            if(!gpsEnabled)gps=null;if(!networkEnabled)network=null;
            if(!gpsEnabled&&!networkEnabled){state="provider_unavailable";return null;}
            if((gpsEnabled&&!gpsSubscribed)||(networkEnabled&&!networkSubscribed))start();
            state="waiting_location";
        }catch(Exception unavailable){state="provider_unavailable";return null;}
        boolean goodGps=CoarseLocationPolicy.usable(gps,now,maxAge,maxAccuracy);
        boolean goodNetwork=CoarseLocationPolicy.usable(network,now,maxAge,maxAccuracy);
        Location selected;
        if (goodGps&&(!goodNetwork||gps.getAccuracy()<=50||gps.getAccuracy()<=network.getAccuracy()))selected=gps;
        else if (goodNetwork)selected=network;
        else if (gps==null)selected=network;
        else if (network==null)selected=gps;
        else selected=gps.getElapsedRealtimeNanos()>network.getElapsedRealtimeNanos()?gps:network;
        return selected==null?null:new Location(selected);
    }
    /** Read the already subscribed network source without choosing a GPS fallback. */
    Location latestNetwork(long now, long maxAge, double maxAccuracy) {
        latest(now, maxAge, maxAccuracy); // Refresh permissions/provider state using the existing stream.
        return CoarseLocationPolicy.usable(network, now, maxAge, maxAccuracy) ? new Location(network) : null;
    }
    public String state() { return state; }
    public void stop() {
        if (manager!=null)try { manager.removeUpdates(listener); } catch (Exception ignored) { }
        gpsSubscribed=false;networkSubscribed=false;gps=null;network=null;
    }
}
