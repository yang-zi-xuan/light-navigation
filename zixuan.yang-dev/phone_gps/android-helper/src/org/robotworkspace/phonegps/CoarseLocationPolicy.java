package org.robotworkspace.phonegps;

import android.location.Location;
import org.json.JSONObject;

/** Pure quality/geometry rules shared by the pluggable module and offline tests. */
final class CoarseLocationPolicy {
    static boolean usable(Location value,long now,long maxAge,double maxAccuracy) {
        if (value==null||value.isFromMockProvider()||!value.hasAccuracy())return false;
        double accuracy=value.getAccuracy();
        long fix=value.getElapsedRealtimeNanos()/1000000L;
        return value.getElapsedRealtimeNanos()>0&&fix<=now&&now-fix<=maxAge
                &&RouteModel.finite(accuracy)&&accuracy>0&&accuracy<=maxAccuracy
                &&RouteModel.finite(value.getLongitude())&&Math.abs(value.getLongitude())<=180
                &&RouteModel.finite(value.getLatitude())&&Math.abs(value.getLatitude())<=90
                &&("gps".equals(value.getProvider())||"network".equals(value.getProvider())
                    ||CoarseLocationModule.hasProvider(value.getProvider()));
    }
    static String issue(Location value,long now,long maxAge,double maxAccuracy) {
        if(value==null)return "waiting_location";
        if(value.isFromMockProvider())return "error";
        long fix=value.getElapsedRealtimeNanos()/1000000L;
        if(value.getElapsedRealtimeNanos()<=0||fix>now)return "error";
        if(now-fix>maxAge)return "stale_location";
        if(!value.hasAccuracy()||!RouteModel.finite(value.getAccuracy())||value.getAccuracy()<=0||value.getAccuracy()>maxAccuracy)
            return "poor_accuracy";
        return usable(value,now,maxAge,maxAccuracy)?"ready":"error";
    }
    static JSONObject reference(AmapClient.Point current,AmapClient.Point target,double accuracy,double ratio) throws Exception {
        if(!RouteModel.finite(accuracy)||accuracy<=0||!RouteModel.finite(ratio)||ratio<3)
            throw new IllegalArgumentException("Invalid coarse reference quality");
        double distance=RouteModel.distance(current,target);
        boolean reliable=distance>0&&distance>=accuracy*ratio;
        JSONObject result=new JSONObject().put("distance_m",distance).put("bearing_reliable",reliable)
                .put("reason",reliable?"ready":"target_too_close_for_accuracy");
        if(!reliable)return result.put("geographic_bearing_deg",JSONObject.NULL).put("geographic_direction",JSONObject.NULL);
        double a=Math.toRadians(current.lat),b=Math.toRadians(target.lat),delta=Math.toRadians(target.lon-current.lon);
        double bearing=(Math.toDegrees(Math.atan2(Math.sin(delta)*Math.cos(b),
                Math.cos(a)*Math.sin(b)-Math.sin(a)*Math.cos(b)*Math.cos(delta)))+360)%360;
        String[] labels={"N","NE","E","SE","S","SW","W","NW"};
        return result.put("geographic_bearing_deg",bearing).put("geographic_direction",labels[((int)Math.floor((bearing+22.5)/45))%8]);
    }
}
