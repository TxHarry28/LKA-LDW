package com.oem.adas;

import android.util.Log;
import org.json.JSONArray;
import org.json.JSONException;
import org.json.JSONObject;
import java.util.ArrayDeque;

/**
 * DiagnosticLog — static diagnostic store for LDW/LKA events and DTC codes.
 * Satisfies FR-LDW-10, FR-LKA-14, and PR-PERF-* fault logging.
 */
public class DiagnosticLog {

    private static final String TAG         = "AdasDiag";
    private static final int    MAX_ENTRIES = 500;

    // Active DTC — single active fault code at a time
    private static volatile String sActiveDtc = "";

    // In-memory circular event log
    private static final ArrayDeque<JSONObject> sLog = new ArrayDeque<>();

    // -----------------------------------------------------------------------
    // DTC management
    // -----------------------------------------------------------------------

    /** Sets the active DTC fault code and logs it. */
    public static void setDtc(String dtcCode) {
        sActiveDtc = dtcCode;
        Log.e(TAG, "DTC SET: " + dtcCode);
        try {
            JSONObject e = new JSONObject();
            e.put("type",   "DTC");
            e.put("code",   dtcCode);
            e.put("ts_ms",  System.currentTimeMillis());
            appendEntry(e);
        } catch (JSONException ex) {
            Log.w(TAG, "JSON error in setDtc");
        }
    }

    /** Returns the current active DTC code, or empty string if none. */
    public static String getActiveDtc() {
        return sActiveDtc;
    }

    /** Clears the active DTC — only call after the fault is resolved. */
    public static void clearDtc() {
        Log.i(TAG, "DTC CLEARED: " + sActiveDtc);
        sActiveDtc = "";
    }

    // -----------------------------------------------------------------------
    // Event logging
    // -----------------------------------------------------------------------

    /** Log a LDW departure event (FR-LDW-10). */
    public static void logLdwEvent(float speedKmh, float offsetCm,
                                   String direction, boolean alertIssued) {
        Log.i(TAG, String.format("LDW speed=%.1f offset=%.1f dir=%s alert=%b",
                speedKmh, offsetCm, direction, alertIssued));
        try {
            JSONObject e = new JSONObject();
            e.put("type",       "LDW_EVENT");
            e.put("ts_ms",      System.currentTimeMillis());
            e.put("speed_kmh",  speedKmh);
            e.put("offset_cm",  offsetCm);
            e.put("direction",  direction);
            e.put("alert",      alertIssued);
            appendEntry(e);
        } catch (JSONException ex) {
            Log.w(TAG, "JSON error in logLdwEvent");
        }
    }

    /** Log a LKA torque correction event (FR-LKA-14). */
    public static void logLkaEvent(float torqueNm, float offsetCm, float dtSec) {
        Log.i(TAG, String.format("LKA torque=%.2f offset=%.1f dt=%.3f",
                torqueNm, offsetCm, dtSec));
        try {
            JSONObject e = new JSONObject();
            e.put("type",       "LKA_EVENT");
            e.put("ts_ms",      System.currentTimeMillis());
            e.put("torque_nm",  torqueNm);
            e.put("offset_cm",  offsetCm);
            e.put("dt_sec",     dtSec);
            appendEntry(e);
        } catch (JSONException ex) {
            Log.w(TAG, "JSON error in logLkaEvent");
        }
    }

    // -----------------------------------------------------------------------
    // Export — used by IAdasService.exportDiagnosticLog()
    // -----------------------------------------------------------------------

    /** Returns the full in-memory log as a JSON string. */
    public static String exportDiagnosticLog() {
        synchronized (sLog) {
            return new JSONArray(sLog).toString();
        }
    }

    // -----------------------------------------------------------------------
    // Internal
    // -----------------------------------------------------------------------
    private static void appendEntry(JSONObject entry) {
        synchronized (sLog) {
            if (sLog.size() >= MAX_ENTRIES) sLog.pollFirst();
            sLog.addLast(entry);
        }
    }
}