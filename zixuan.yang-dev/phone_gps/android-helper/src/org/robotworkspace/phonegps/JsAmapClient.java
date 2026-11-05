package org.robotworkspace.phonegps;

import org.json.JSONArray;
import org.json.JSONObject;
import java.util.ArrayList;
import java.util.List;

/** The same phone Web JS key powers display, conversion, walking and search. */
final class JsAmapClient extends AmapClient {
    private final PhoneMapView view;
    JsAmapClient(PhoneMapView view) {
        if (view == null) throw new IllegalArgumentException("Missing phone map");
        this.view = view;
    }

    @Override Point convert(String ignored, Point gps) throws Failure {
        try {
            JSONObject result = view.request("convert", new JSONObject().put("point", pair(gps)));
            return new Point(number(result.get("longitude")), number(result.get("latitude")));
        } catch (Failure e) { throw e; }
        catch (Exception e) { throw new Failure("invalid_conversion", "高德 JS 返回的转换位置无效"); }
    }

    @Override RouteModel walking(String ignored, Point origin, Point destination) throws Failure {
        try {
            JSONObject result = view.request("walking", new JSONObject().put("origin", pair(origin))
                    .put("destination", pair(destination)));
            return RouteModel.parse(result);
        } catch (Failure e) { throw e; }
        catch (Exception e) { throw new Failure("invalid_route", "高德 JS 返回的步行路线不完整"); }
    }

    @Override List<Poi> search(String ignored, String keywords, String city) throws Failure {
        try {
            if (keywords == null || keywords.trim().isEmpty() || keywords.length() > 200 || (city != null && city.length() > 100))
                throw new Failure("invalid_request", "请填写有效的目的地名称和城市");
            JSONObject result = view.request("search", new JSONObject().put("keywords", keywords)
                    .put("city", city == null ? "" : city));
            JSONArray items = result.getJSONArray("pois");
            if (items.length() > 20) throw new Failure("invalid_response", "高德搜索结果超出限制");
            ArrayList<Poi> pois = new ArrayList<Poi>();
            for (int i = 0; i < items.length(); i++) {
                JSONObject item = items.getJSONObject(i);
                pois.add(new Poi(RouteStore.cleanText(item.getString("name"), 500),
                        RouteStore.cleanText(item.getString("address"), 1000),
                        new Point(number(item.get("longitude")), number(item.get("latitude")))));
            }
            return pois;
        } catch (Failure e) { throw e; }
        catch (Exception e) { throw new Failure("invalid_response", "高德 JS 返回的地点结果无效"); }
    }

    private static JSONArray pair(Point value) throws Exception {
        if (value == null) throw new IllegalArgumentException("Missing coordinate");
        return new JSONArray().put(value.lon).put(value.lat);
    }

    private static double number(Object value) {
        if (!(value instanceof Number)) throw new IllegalArgumentException("Invalid coordinate");
        double number = ((Number) value).doubleValue();
        if (!RouteModel.finite(number)) throw new IllegalArgumentException("Invalid coordinate");
        return number;
    }
}
