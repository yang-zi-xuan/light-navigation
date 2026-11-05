package org.robotworkspace.phonegps;

import android.app.Activity;
import android.content.Intent;
import android.os.Bundle;

/** Compatibility component: all location and navigation now share one map page. */
public final class LocationActivity extends Activity {
    @Override public void onCreate(Bundle saved) {
        super.onCreate(saved);
        forward(getIntent());
    }

    @Override protected void onNewIntent(Intent intent) {
        super.onNewIntent(intent);
        forward(intent);
    }

    private void forward(Intent incoming) {
        Intent target = new Intent(this, NavigationActivity.class)
                .addFlags(Intent.FLAG_ACTIVITY_NEW_TASK | Intent.FLAG_ACTIVITY_CLEAR_TOP);
        if (incoming != null && incoming.getExtras() != null) target.putExtras(incoming.getExtras());
        target.putExtra("navigation_action", "gps_stream");
        startActivity(target);
        finish();
    }
}
