package com.oem.adas;

import android.content.BroadcastReceiver;
import android.content.Context;
import android.content.Intent;
import android.os.Build;
import android.util.Log;

/**
 * BootReceiver — listens for BOOT_COMPLETED and starts AdasMainService.
 * Declared in AndroidManifest.xml with directBootAware="true" so it
 * fires even before the user unlocks the device (required for automotive).
 */
public class BootReceiver extends BroadcastReceiver {

    private static final String TAG = "AdasBootReceiver";

    @Override
    public void onReceive(Context context, Intent intent) {
        String action = intent.getAction();

        if (Intent.ACTION_BOOT_COMPLETED.equals(action) ||
                Intent.ACTION_LOCKED_BOOT_COMPLETED.equals(action)) {

            Log.i(TAG, "Boot Ḍreceived: " + action + " — starting AdasMainService");

            Intent serviceIntent = new Intent(context, AdasMainService.class);

            if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.O) {
                context.startForegroundService(serviceIntent);
            } else {
                context.startService(serviceIntent);
            }
        }
    }
}