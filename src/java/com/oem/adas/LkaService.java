package com.oem.adas;

import android.os.SystemClock;
import android.util.Log;

/**
 * LkaService — Lane Keeping Assist logic.
 *
 * Depends on LdwService being ACTIVE (FR-LKA-01).
 * Reads LaneData via JNI (same NativeBridge as LdwService).
 * Sends torque commands to EPS ECU via CAN (stub: CanBusManager).
 */
public class LkaService {

    private static final String TAG = "LkaService";

    // LKA states (FR-LKA-13)
    public static final int STATE_STANDBY    = 0;
    public static final int STATE_ACTIVE     = 1;
    public static final int STATE_CORRECTING = 2;
    public static final int STATE_OVERRIDE   = 3;
    public static final int STATE_DEGRADED    = 4;
    public static final int STATE_UNAVAILABLE = 5;

    // FRD thresholds
    private static final float OFFSET_THRESHOLD_CM   = 25.0f;  // FR-LKA-03
    private static final float VEL_THRESHOLD_MS      = 0.2f;   // FR-LKA-03
    private static final float OVERRIDE_TORQUE_NM    = 3.0f;   // FR-LKA-06
    private static final float SPEED_MIN_KMH         = 60.0f;  // FR-LKA-11
    private static final float SPEED_MAX_KMH         = 180.0f; // FR-LKA-11
    private static final float MIN_CURVE_RADIUS_M    = 125.0f; // FR-LKA-12
    private static final long  OVERRIDE_SUSPEND_MS   = 5000L;  // FR-LKA-07
    private static final long  HANDS_OFF_THRESHOLD_MS = 15000L;// FR-LKA output spec

    // Runtime state
    private volatile int   lkaState       = STATE_STANDBY;
    private volatile float prevTorqueNm   = 0.f;
    private volatile long  overrideStartMs = 0L;
    private volatile long  lkaActiveStartMs = 0L;
    private volatile long  lastEvalTimeMs  = 0L;

    // Vehicle data
    private volatile float vehicleSpeedKmh = 0.f;
    private volatile float driverTorqueNm  = 0.f;
    private volatile float roadRadiusM     = Float.MAX_VALUE;
    private volatile boolean turnLeft      = false;
    private volatile boolean turnRight     = false;
    private volatile boolean epsAvailable  = true;
    private volatile boolean userEnabled   = true;

    // JNI
    private native float nativeComputeTorque(
            float lateralOffsetCm, float lateralVelocityMs,
            float prevTorqueNm, float dtSec);

    static { System.loadLibrary("adas_native"); }

    private LdwService mLdwService;

    public void setLdwService(LdwService svc) { mLdwService = svc; }
    public void setUserEnabled(boolean enabled) { userEnabled = enabled; }
    public boolean isUserEnabled() { return userEnabled; }

    /** Main evaluation — called from AdasMainService at 30 FPS */
    public void evaluate(float offsetCm, float latVelMs, float ttlc,
                         boolean departLeft, boolean departRight) {
        long startTime = SystemClock.elapsedRealtime();

        if (!userEnabled) {
            setLkaState(STATE_STANDBY);
            lastEvalTimeMs = SystemClock.elapsedRealtime() - startTime;
            return;
        }

        // Gate: LDW must be ACTIVE (FR-LKA-01)
        if (mLdwService == null ||
                mLdwService.getLdwState() != LdwService.STATE_ACTIVE) {
            setLkaState(STATE_STANDBY);
            lastEvalTimeMs = SystemClock.elapsedRealtime() - startTime;
            return;
        }

        // Gate: EPS availability (FR-LKA-09 / FR-LKA-FC)
        if (!epsAvailable) {
            rampTorqueToZero();
            setLkaState(STATE_UNAVAILABLE);
            DiagnosticLog.setDtc("DTC-LKA-001");
            lastEvalTimeMs = SystemClock.elapsedRealtime() - startTime;
            return;
        }

        // Gate: speed window (FR-LKA-11)
        if (vehicleSpeedKmh < SPEED_MIN_KMH || vehicleSpeedKmh > SPEED_MAX_KMH) {
            rampTorqueToZero();
            setLkaState(STATE_STANDBY);
            lastEvalTimeMs = SystemClock.elapsedRealtime() - startTime;
            return;
        }

        // Gate: road curvature (FR-LKA-12)
        if (roadRadiusM < MIN_CURVE_RADIUS_M) {
            rampTorqueToZero();
            setLkaState(STATE_STANDBY);
            lastEvalTimeMs = SystemClock.elapsedRealtime() - startTime;
            return;
        }

        // Gate: driver override (FR-LKA-06)
        if (Math.abs(driverTorqueNm) > OVERRIDE_TORQUE_NM) {
            rampTorqueToZero();
            overrideStartMs = SystemClock.elapsedRealtime();
            setLkaState(STATE_OVERRIDE);
            Log.i(TAG, "Driver override detected");
            playAudio("OVERRIDE");
            lastEvalTimeMs = SystemClock.elapsedRealtime() - startTime;
            return;
        }

        // Gate: post-override suspension (FR-LKA-07)
        if (lkaState == STATE_OVERRIDE) {
            long elapsed = SystemClock.elapsedRealtime() - overrideStartMs;
            if (elapsed < OVERRIDE_SUSPEND_MS) {
                lastEvalTimeMs = SystemClock.elapsedRealtime() - startTime;
                return;
            }
        }

        // Gate: turn signal suppression (FR-LKA-08)
        if ((turnLeft && departLeft) || (turnRight && departRight)) {
            rampTorqueToZero();
            setLkaState(STATE_STANDBY);
            lastEvalTimeMs = SystemClock.elapsedRealtime() - startTime;
            return;
        }

        // --- Correction threshold (FR-LKA-03) ---
        boolean shouldCorrect =
                Math.abs(offsetCm) > OFFSET_THRESHOLD_CM &&
                        Math.abs(latVelMs) > VEL_THRESHOLD_MS;

        if (!shouldCorrect) {
            setLkaState(STATE_ACTIVE);
            rampTorqueToZero();
            lastEvalTimeMs = SystemClock.elapsedRealtime() - startTime;
            return;
        }

        // --- Compute torque (FR-LKA-02/04/05) ---
        float dt = 1.0f / 30.0f;
        float torque = nativeComputeTorque(offsetCm, latVelMs, prevTorqueNm, dt);

        // --- Send to EPS via CAN (FR-LKA-03) ---
        sendEpsCommand(torque);

        // --- Hands-off detection ---
        long handsFreeMs = SystemClock.elapsedRealtime() - lkaActiveStartMs;
        if (Math.abs(driverTorqueNm) < 0.5f && handsFreeMs > HANDS_OFF_THRESHOLD_MS) {
            sendHmi("Hands on Wheel");
        }

        prevTorqueNm = torque;
        setLkaState(STATE_CORRECTING);
        DiagnosticLog.logLkaEvent(torque, offsetCm, dt);
        lastEvalTimeMs = SystemClock.elapsedRealtime() - startTime;
    }

    private void sendEpsCommand(float torqueNm) {
        Log.d(TAG, "EPS CAN torque=" + torqueNm + " Nm");
    }

    private void rampTorqueToZero() {
        prevTorqueNm = 0.f;
        sendEpsCommand(0.f);
    }

    private void setLkaState(int newState) {
        if (lkaState != newState) {
            boolean wasActive = (lkaState == STATE_ACTIVE || lkaState == STATE_CORRECTING);
            boolean nowActive = (newState == STATE_ACTIVE || newState == STATE_CORRECTING);
            if (!wasActive && nowActive) {
                lkaActiveStartMs = SystemClock.elapsedRealtime();
                playAudio("ENGAGED");
            }
            lkaState = newState;
            sendHmi("LKA_STATE_" + newState);
            Log.i(TAG, "LKA state: " + newState);
        }
    }

    public void onSpeedChanged(float kmh)           { vehicleSpeedKmh = kmh; }
    public void onDriverTorqueChanged(float nm)     { driverTorqueNm  = nm; }
    public void onRoadRadiusChanged(float m)        { roadRadiusM     = m; }
    public void onTurnSignalChanged(boolean l, boolean r) { turnLeft = l; turnRight = r; }
    public void onEpsAvailabilityChanged(boolean ok){ epsAvailable     = ok; }

    public int getLkaState() { return lkaState; }
    public int getLatencyMs() { return (int) lastEvalTimeMs; }

    private void sendHmi(String msg) { Log.i(TAG, "HMI: " + msg); }
    private void playAudio(String event) { Log.i(TAG, "Audio: LKA " + event); }
}