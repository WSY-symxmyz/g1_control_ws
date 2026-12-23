package com.asanolab.g1.questreader;

import android.content.Context;
import android.net.wifi.WifiManager;
import android.os.Bundle;
import android.util.Log;
import java.io.File;
import java.nio.file.Files;

public final class MainActivity extends android.app.NativeActivity {
    private WifiManager.WifiLock lock;

    @Override protected void onCreate(Bundle state) {
        getExternalFilesDir(null);  // Creates the folder used for link.conf.
        super.onCreate(state);
    }

    /** Low-latency Wi-Fi while visible, unless link.conf contains wifi_low_latency=0. */
    @Override protected void onResume() {
        super.onResume();
        try {
            File conf = new File(getExternalFilesDir(null), "link.conf");
            if (conf.isFile() && new String(Files.readAllBytes(conf.toPath()), "UTF-8")
                    .contains("wifi_low_latency=0")) {
                Log.i("G1QuestReader", "Wi-Fi low latency off");
                return;
            }
            WifiManager wifi = (WifiManager) getApplicationContext().getSystemService(Context.WIFI_SERVICE);
            lock = wifi.createWifiLock(WifiManager.WIFI_MODE_FULL_LOW_LATENCY, "g1:link");
            lock.setReferenceCounted(false);
            lock.acquire();
            Log.i("G1QuestReader", "Wi-Fi low latency requested");
        } catch (Exception e) {
            Log.w("G1QuestReader", "Wi-Fi lock unavailable", e);
        }
    }

    @Override protected void onPause() {
        if (lock != null && lock.isHeld()) lock.release();
        super.onPause();
    }
}
