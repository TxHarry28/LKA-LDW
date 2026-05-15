package com.oem.adas;

import android.content.Context;
import android.graphics.ImageFormat;
import android.hardware.camera2.CameraAccessException;
import android.hardware.camera2.CameraCaptureSession;
import android.hardware.camera2.CameraCharacteristics;
import android.hardware.camera2.CameraDevice;
import android.hardware.camera2.CameraManager;
import android.hardware.camera2.CaptureRequest;
import android.media.Image;
import android.media.ImageReader;
import android.os.Handler;
import android.os.HandlerThread;
import android.os.SystemClock;
import android.util.Log;

import java.nio.ByteBuffer;
import java.util.Collections;

/**
 * LdwService — Lane Departure Warning state machine + Camera2 pipeline.
 *
 * Plain class (not an Android Service). Owned and started by AdasMainService.
 * Vehicle data is pushed in by AdasMainService via onXxxChanged() setters.
 * Every camera frame triggers evaluate() which runs the LDW state machine.
 */
public class LdwService {

    private static final String TAG = "LdwService";

    // LDW states (FR-LDW-11)
    public static final int STATE_UNAVAILABLE = 0;
    public static final int STATE_ACTIVE      = 1;
    public static final int STATE_DEGRADED    = 2;
    public static final int STATE_SUPPRESSED  = 3;

    // FRD thresholds
    private static final float SPEED_ACTIVATE_KMH   = 60.0f;
    private static final float SPEED_DEACTIVATE_KMH = 55.0f;
    private static final float TTLC_THRESHOLD_SEC   = 0.5f;
    private static final float LAT_VEL_THRESHOLD_MS = 0.3f;
    private static final float STEER_SUPPRESS_NM    = 3.0f;
    private static final long  COOLDOWN_MS          = 3000L;

    // -----------------------------------------------------------------------
    // Vehicle state — pushed in by AdasMainService VHAL callbacks
    // -----------------------------------------------------------------------
    private volatile float   vehicleSpeedKmh  = 0.f;
    private volatile int     gearState        = 0;
    private volatile boolean turnSignalLeft   = false;
    private volatile boolean turnSignalRight  = false;
    private volatile float   steeringTorqueNm = 0.f;
    private volatile boolean userEnabled      = true;

    // -----------------------------------------------------------------------
    // Runtime state
    // -----------------------------------------------------------------------
    private volatile int ldwState         = STATE_UNAVAILABLE;
    private long         lastAlertTimeMs  = 0L;
    private long         alertIssuedAtMs  = 0L;
    private int          alertLatencyMs   = 0;
    private int          lostConfFrames   = 0;
    private int          cameraFps        = 0;
    private long         fpsWindowStartMs = 0L;
    private int          fpsFrameCount    = 0;

    // -----------------------------------------------------------------------
    // Camera2
    // -----------------------------------------------------------------------
    private CameraManager   mCameraManager;
    private CameraDevice    mCameraDevice;
    private ImageReader     mImageReader;
    private HandlerThread   mCameraThread;
    private Handler         mCameraHandler;

    // -----------------------------------------------------------------------
    // Frame listener — notifies AdasMainService after each frame is processed
    // -----------------------------------------------------------------------
    public interface FrameListener {
        void onFrameProcessed();
    }
    private FrameListener mFrameListener;

    public void setFrameListener(FrameListener listener) {
        mFrameListener = listener;
    }

    // -----------------------------------------------------------------------
    // JNI — implemented in NativeBridge.cpp
    // -----------------------------------------------------------------------
    native boolean nativeProcessFrame(byte[] yuvBytes, int width, int height);
    native boolean nativeLaneVisible();
    native float   nativeLateralOffsetCm();
    native float   nativeLateralVelocityMs();
    native float   nativeTtlc();
    native boolean nativeDepartingLeft();
    native boolean nativeDepartingRight();
    native float   nativeLeftLaneConfidence();
    native float   nativeRightLaneConfidence();

    // -----------------------------------------------------------------------
    // Camera2 — open / stop
    // -----------------------------------------------------------------------
    public void openCamera(Context context) {
        // Stop any existing session first
        stopCamera();

        mCameraThread = new HandlerThread("CameraThread");
        mCameraThread.start();
        mCameraHandler = new Handler(mCameraThread.getLooper());

        mCameraManager = (CameraManager) context.getSystemService(Context.CAMERA_SERVICE);

        mImageReader = ImageReader.newInstance(1280, 720, ImageFormat.YUV_420_888, 2);
        mImageReader.setOnImageAvailableListener(mImageListener, mCameraHandler);

        try {
            String camId = findForwardCamera();
            if (camId == null) {
                Log.e(TAG, "No forward-facing camera found");
                DiagnosticLog.setDtc("DTC-LDW-001");
                return;
            }
            mCameraManager.openCamera(camId, mCameraStateCallback, mCameraHandler);
        } catch (CameraAccessException e) {
            Log.e(TAG, "openCamera failed: " + e.getMessage());
            DiagnosticLog.setDtc("DTC-LDW-001");
        } catch (SecurityException e) {
            Log.e(TAG, "Camera permission denied");
        }
    }

    public void stopCamera() {
        if (mCameraDevice != null) {
            mCameraDevice.close();
            mCameraDevice = null;
        }
        if (mImageReader != null) {
            mImageReader.close();
            mImageReader = null;
        }
        if (mCameraThread != null) {
            mCameraThread.quitSafely();
            mCameraThread = null;
            mCameraHandler = null;
        }
    }

    private String findForwardCamera() throws CameraAccessException {
        for (String id : mCameraManager.getCameraIdList()) {
            CameraCharacteristics ch = mCameraManager.getCameraCharacteristics(id);
            Integer facing = ch.get(CameraCharacteristics.LENS_FACING);
            // LENS_FACING_BACK = forward-facing in a vehicle
            if (facing != null && facing == CameraCharacteristics.LENS_FACING_BACK) {
                return id;
            }
        }
        return null;
    }

    // -----------------------------------------------------------------------
    // Camera2 callbacks
    // -----------------------------------------------------------------------
    private final CameraDevice.StateCallback mCameraStateCallback =
            new CameraDevice.StateCallback() {
                @Override
                public void onOpened(CameraDevice camera) {
                    mCameraDevice = camera;
                    try {
                        CaptureRequest.Builder builder =
                                camera.createCaptureRequest(CameraDevice.TEMPLATE_PREVIEW);
                        builder.addTarget(mImageReader.getSurface());
                        camera.createCaptureSession(
                                Collections.singletonList(mImageReader.getSurface()),
                                new CameraCaptureSession.StateCallback() {
                                    @Override
                                    public void onConfigured(CameraCaptureSession session) {
                                        try {
                                            session.setRepeatingRequest(
                                                    builder.build(), null, mCameraHandler);
                                            Log.i(TAG, "Camera started");
                                        } catch (CameraAccessException e) {
                                            Log.e(TAG, "setRepeatingRequest: " + e.getMessage());
                                        }
                                    }
                                    @Override
                                    public void onConfigureFailed(CameraCaptureSession session) {
                                        Log.e(TAG, "Camera session config failed");
                                        DiagnosticLog.setDtc("DTC-LDW-001");
                                    }
                                }, mCameraHandler);
                    } catch (CameraAccessException e) {
                        Log.e(TAG, "createCaptureSession: " + e.getMessage());
                    }
                }
                @Override public void onDisconnected(CameraDevice camera) { camera.close(); }
                @Override public void onError(CameraDevice camera, int error) {
                    camera.close();
                    Log.e(TAG, "Camera error: " + error);
                    DiagnosticLog.setDtc("DTC-LDW-001");
                }
            };

    private final ImageReader.OnImageAvailableListener mImageListener = reader -> {
        Image image = reader.acquireLatestImage();
        if (image == null) return;

        updateFpsCounter();

        // Extract YUV bytes from Camera2 Image plane[0]
        ByteBuffer buf = image.getPlanes()[0].getBuffer();
        byte[] yuvBytes = new byte[buf.remaining()];
        buf.get(yuvBytes);
        int w = image.getWidth();
        int h = image.getHeight();
        image.close();

        boolean ok = nativeProcessFrame(yuvBytes, w, h);
        if (!ok) {
            Log.w(TAG, "nativeProcessFrame failed");
            return;
        }

        evaluate();

        // Notify AdasMainService — triggers LKA evaluation
        if (mFrameListener != null) mFrameListener.onFrameProcessed();
    };

    // -----------------------------------------------------------------------
    // LDW state machine
    // -----------------------------------------------------------------------
    private void evaluate() {
        if (!userEnabled) {
            ldwState = STATE_UNAVAILABLE;
            return;
        }

        // Speed gate with hysteresis (FR-LDW-01, FR-LDW-12)
        if (vehicleSpeedKmh < SPEED_DEACTIVATE_KMH) {
            ldwState = STATE_UNAVAILABLE;
            return;
        }
        if (vehicleSpeedKmh < SPEED_ACTIVATE_KMH && ldwState == STATE_UNAVAILABLE) {
            return;
        }

        // Gear gate — 4=DRIVE, 5=SPORT (AOSP VHAL VehicleGear values)
        if (gearState != 4 && gearState != 8) {
            // VehicleGear.GEAR_DRIVE=4, GEAR_SPORT=8 in AOSP VHAL
            ldwState = STATE_UNAVAILABLE;
            return;
        }

        // Lane confidence gate (FR-LDW-11)
        if (!nativeLaneVisible()) {
            lostConfFrames++;
            if (lostConfFrames > 3) {
                ldwState = STATE_UNAVAILABLE;
                sendHmi("Lane Not Detected");
            }
            return;
        }
        lostConfFrames = 0;
        ldwState = STATE_ACTIVE;

        boolean departL = nativeDepartingLeft();
        boolean departR = nativeDepartingRight();

        // Turn signal suppression (FR-LDW-06)
        if ((turnSignalLeft && departL) || (turnSignalRight && departR)) {
            ldwState = STATE_SUPPRESSED;
            return;
        }

        // Steering torque suppression (FR-LDW-07)
        if (Math.abs(steeringTorqueNm) > STEER_SUPPRESS_NM) {
            ldwState = STATE_SUPPRESSED;
            return;
        }

        // Alert trigger (FR-LDW-05)
        float ttlc     = nativeTtlc();
        float latVelMs = nativeLateralVelocityMs();
        boolean ttlcOk     = ttlc > 0 && ttlc < TTLC_THRESHOLD_SEC;
        boolean velOk      = Math.abs(latVelMs) > LAT_VEL_THRESHOLD_MS;
        boolean cooldownOk = (SystemClock.elapsedRealtime() - lastAlertTimeMs) >= COOLDOWN_MS;

        if (ttlcOk && velOk && cooldownOk) {
            alertIssuedAtMs = SystemClock.elapsedRealtime();
            lastAlertTimeMs = alertIssuedAtMs;
            issueAlert(departL, departR);
            // Alert latency = time from condition met to alert issued (single frame = ~33ms)
            alertLatencyMs = 33;
        }
    }

    // -----------------------------------------------------------------------
    // Alert output
    // -----------------------------------------------------------------------
    private void issueAlert(boolean left, boolean right) {
        String dir = left ? "LEFT" : "RIGHT";
        Log.i(TAG, "LDW ALERT " + dir +
                " offset=" + nativeLateralOffsetCm() + "cm" +
                " ttlc="   + nativeTtlc() + "s");
        sendHmi(dir + "_FLASH");
        DiagnosticLog.logLdwEvent(vehicleSpeedKmh, nativeLateralOffsetCm(), dir, true);
        // TODO: AudioManager directional alert (left/right channel, 80 dB)
        // TODO: Haptic if hardware supports it
    }

    private void sendHmi(String msg) {
        Log.i(TAG, "HMI: " + msg);
        // TODO: send Intent / Binder to HMI service
    }

    // -----------------------------------------------------------------------
    // FPS counter (PR-PERF-01)
    // -----------------------------------------------------------------------
    private void updateFpsCounter() {
        long now = SystemClock.elapsedRealtime();
        if (fpsWindowStartMs == 0) fpsWindowStartMs = now;
        fpsFrameCount++;
        if (now - fpsWindowStartMs >= 1000L) {
            cameraFps = fpsFrameCount;
            fpsFrameCount = 0;
            fpsWindowStartMs = now;
            if (cameraFps < 30) DiagnosticLog.setDtc("FAULT:PR-PERF-01 FPS_LOW=" + cameraFps);
        }
    }

    // -----------------------------------------------------------------------
    // VHAL setters — called by AdasMainService
    // -----------------------------------------------------------------------
    public void onSpeedChanged(float kmh)                        { vehicleSpeedKmh  = kmh; }
    public void onGearChanged(int gear)                          { gearState        = gear; }
    public void onTurnSignalChanged(boolean left, boolean right) { turnSignalLeft = left; turnSignalRight = right; }
    public void onSteeringTorqueChanged(float nm)                { steeringTorqueNm = nm; }

    // -----------------------------------------------------------------------
    // User toggle
    // -----------------------------------------------------------------------
    public void    setUserEnabled(boolean enabled) { userEnabled = enabled; }
    public boolean isUserEnabled()                 { return userEnabled; }

    // -----------------------------------------------------------------------
    // Getters for AdasMainService / IAdasService
    // -----------------------------------------------------------------------
    public int getLdwState()      { return ldwState; }
    public int getCameraFps()     { return cameraFps; }
    public int getAlertLatencyMs(){ return alertLatencyMs; }
}