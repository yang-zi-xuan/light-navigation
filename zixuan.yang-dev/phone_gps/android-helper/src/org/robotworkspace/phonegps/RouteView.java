package org.robotworkspace.phonegps;

import android.content.Context;
import android.graphics.Canvas;
import android.graphics.Color;
import android.graphics.Paint;
import android.graphics.Path;
import android.view.View;
import java.util.ArrayList;
import java.util.List;

/** Route schematic only: deliberately not a fabricated street/tile map. */
final class RouteView extends View {
    private final Paint paint = new Paint(Paint.ANTI_ALIAS_FLAG);
    private RouteModel route;
    private AmapClient.Point current, destination;
    private List<AmapClient.Point> waypoints = new ArrayList<AmapClient.Point>();
    private boolean preview;
    RouteView(Context context) { super(context); }
    void update(RouteModel route, AmapClient.Point current, AmapClient.Point destination,
                List<AmapClient.Point> waypoints, boolean preview) {
        this.route = route; this.current = current; this.destination = destination;
        this.waypoints = new ArrayList<AmapClient.Point>(waypoints); this.preview = preview; invalidate();
    }
    @Override protected void onDraw(Canvas canvas) {
        super.onDraw(canvas);
        canvas.drawColor(Color.rgb(24, 35, 47));
        paint.setColor(Color.rgb(184, 198, 211)); paint.setTextSize(30); paint.setStyle(Paint.Style.FILL);
        canvas.drawText(preview ? "路线预览 · 北向上 · 尚未开始导航" : "路线示意 · 北向上 · 非道路底图", 18, 40, paint);
        if (route == null || route.segments.isEmpty()) {
            canvas.drawText("等待新鲜定位和完整规划，或加载历史路线", 18, getHeight() / 2f, paint); return;
        }
        double minX = Double.POSITIVE_INFINITY, maxX = Double.NEGATIVE_INFINITY;
        double minY = Double.POSITIVE_INFINITY, maxY = Double.NEGATIVE_INFINITY;
        double cos = Math.cos(Math.toRadians(route.segments.get(0).a.lat));
        for (RouteModel.Step step : route.steps) for (AmapClient.Point p : step.points) {
            minX = Math.min(minX, p.lon * cos); maxX = Math.max(maxX, p.lon * cos);
            minY = Math.min(minY, p.lat); maxY = Math.max(maxY, p.lat);
        }
        if (current != null) {
            minX = Math.min(minX, current.lon * cos); maxX = Math.max(maxX, current.lon * cos);
            minY = Math.min(minY, current.lat); maxY = Math.max(maxY, current.lat);
        }
        if (destination != null) {
            minX = Math.min(minX, destination.lon * cos); maxX = Math.max(maxX, destination.lon * cos);
            minY = Math.min(minY, destination.lat); maxY = Math.max(maxY, destination.lat);
        }
        for (AmapClient.Point p : waypoints) {
            minX = Math.min(minX, p.lon * cos); maxX = Math.max(maxX, p.lon * cos);
            minY = Math.min(minY, p.lat); maxY = Math.max(maxY, p.lat);
        }
        double width = Math.max(0.00001, maxX - minX), height = Math.max(0.00001, maxY - minY);
        double scale = Math.min((getWidth() - 70) / width, (getHeight() - 120) / height);
        float left = (float) ((getWidth() - width * scale) / 2), top = 65;
        Path path = new Path(); boolean first = true;
        for (RouteModel.Step step : route.steps) for (AmapClient.Point p : step.points) {
            float x = left + (float) ((p.lon * cos - minX) * scale);
            float y = top + (float) ((maxY - p.lat) * scale);
            if (first) { path.moveTo(x, y); first = false; } else path.lineTo(x, y);
        }
        paint.setStyle(Paint.Style.STROKE); paint.setStrokeWidth(9); paint.setColor(Color.rgb(68, 181, 255));
        canvas.drawPath(path, paint); paint.setStyle(Paint.Style.FILL);
        for (int i = 0; i < waypoints.size(); i++) {
            AmapClient.Point p = waypoints.get(i);
            float x = left + (float) ((p.lon * cos - minX) * scale);
            float y = top + (float) ((maxY - p.lat) * scale);
            paint.setColor(Color.rgb(219, 153, 255)); canvas.drawCircle(x, y, 12, paint);
            paint.setColor(Color.WHITE); paint.setTextSize(24);
            canvas.drawText(Integer.toString(i + 1), x + 14, y - 10, paint);
        }
        if (destination != null) {
            paint.setColor(Color.rgb(255, 164, 73));
            canvas.drawCircle(left + (float) ((destination.lon * cos - minX) * scale),
                    top + (float) ((maxY - destination.lat) * scale), 13, paint);
        }
        if (current != null) {
            paint.setColor(Color.rgb(98, 230, 171));
            canvas.drawCircle(left + (float) ((current.lon * cos - minX) * scale),
                    top + (float) ((maxY - current.lat) * scale), 13, paint);
        }
        paint.setColor(Color.WHITE); paint.setTextSize(26);
        canvas.drawText(preview ? "紫色：途经点    橙色：目的地（不是当前位置）"
                : "绿色：当前位置    紫色：剩余途经点    橙色：目的地", 18, getHeight() - 18, paint);
    }
}
