// #include "LaneEngine.h"

#include "LaneEngine.h"
#include <android/log.h>
#include <cmath>
#include <numeric>

#define TAG "LaneEngine"
#define LOGI(...) __android_log_print(ANDROID_LOG_INFO,  TAG, __VA_ARGS__)
#define LOGE(...) __android_log_print(ANDROID_LOG_ERROR, TAG, __VA_ARGS__)

// ---------------------------------------------------------------------------
// Moving-average filter for lateral velocity (3-sample, per FR-LDW failure spec)
// ---------------------------------------------------------------------------
static constexpr int FILTER_DEPTH = 3;
static float velHistory[FILTER_DEPTH] = {0.f, 0.f, 0.f};
static int   velIndex = 0;

static float filteredVelocity(float rawVelocity) {
    velHistory[velIndex % FILTER_DEPTH] = rawVelocity;
    velIndex++;
    float sum = 0.f;
    for (int i = 0; i < FILTER_DEPTH; i++) sum += velHistory[i];
    return sum / FILTER_DEPTH;
}

// ---------------------------------------------------------------------------
// Temporal smoothing for lane confidence (3-frame persistence per FR-LDW-FC)
// ---------------------------------------------------------------------------
static constexpr int PERSIST_FRAMES = 3;
static int lostFrameCount = 0;

// ---------------------------------------------------------------------------
// Artifact rejection: ignore lane offset jumps > 50 cm in one frame (FR-LKA-FC)
// ---------------------------------------------------------------------------
static float prevOffsetCm = 0.f;

// ---------------------------------------------------------------------------
// ML model stub — replace with actual TFLite delegate call on your platform
// ---------------------------------------------------------------------------
static bool modelLoaded = false;

bool LaneEngine::init(const char* modelPath) {
    // TODO: Load quantized TFLite model via NNAPI delegate
    // Verify SHA-256 checksum per PR-INF-03 before loading
    // tflite::FlatBufferModel::BuildFromFile(modelPath) ...
    LOGI("LaneEngine::init — model path: %s", modelPath);
    modelLoaded = true;
    return true;
}

void LaneEngine::destroy() {
    modelLoaded = false;
    LOGI("LaneEngine::destroy");
}

bool LaneEngine::process(const uint8_t* yuvData, int width, int height, LaneData& out) {
    if (!modelLoaded || yuvData == nullptr) {
        LOGE("process called before init or with null frame");
        return false;
    }

    // -------------------------------------------------------------------
    // STEP 1: Run ML inference (stub — replace with real NNAPI call)
    //   Outputs: leftBoundaryPx, rightBoundaryPx, leftConf, rightConf
    // -------------------------------------------------------------------
    float leftBoundaryPx  = width * 0.25f;  // stub: 25% from left
    float rightBoundaryPx = width * 0.75f;  // stub: 75% from left
    float leftConf  = 0.85f;
    float rightConf = 0.82f;

    // -------------------------------------------------------------------
    // STEP 2: Convert pixel boundaries to metric offset (FR-LDW-03)
    //   Requires camera-to-road homography calibration.
    //   Using a simplified linear mapping here — replace with your calibration.
    // -------------------------------------------------------------------
    float laneCenterPx  = (leftBoundaryPx + rightBoundaryPx) / 2.0f;
    float vehicleCenterPx = width / 2.0f;
    float pixelsPerCm = (rightBoundaryPx - leftBoundaryPx) / 350.0f; // assume 350 cm lane width
    float rawOffsetCm = (laneCenterPx - vehicleCenterPx) / pixelsPerCm;

    // Artifact rejection: if offset jumps > 50 cm in one frame, reject it (FR-LKA-FC)
    if (fabsf(rawOffsetCm - prevOffsetCm) > 50.0f) {
        LOGI("Frame artifact rejected: offset jump %.1f cm", fabsf(rawOffsetCm - prevOffsetCm));
        rawOffsetCm = prevOffsetCm;
    }
    prevOffsetCm = rawOffsetCm;

    // -------------------------------------------------------------------
    // STEP 3: Lateral velocity (m/s) from frame-to-frame delta
    //   dt assumed 33 ms at 30 FPS. Replace with actual frame timestamp delta.
    // -------------------------------------------------------------------
    static float prevOffsetMs = 0.f;
    constexpr float DT_SEC = 1.0f / 30.0f;
    float rawVelocity = (rawOffsetCm - prevOffsetMs) / (DT_SEC * 100.0f); // cm/s → m/s
    prevOffsetMs = rawOffsetCm;

    // 3-sample moving average to suppress bumpy-road transients (FR-LDW failure spec)
    float latVel = filteredVelocity(rawVelocity);

    // -------------------------------------------------------------------
    // STEP 4: TTLC (FR-LDW-04)
    //   ttlc = distance_to_boundary / lateral_velocity
    // -------------------------------------------------------------------
    float distToBoundaryCm = fabsf(rawOffsetCm) > 0
                             ? (rawOffsetCm > 0
                                ? (rightBoundaryPx - vehicleCenterPx) / pixelsPerCm - rawOffsetCm
                                : rawOffsetCm + (vehicleCenterPx - leftBoundaryPx) / pixelsPerCm)
                             : 175.0f; // center of lane

    float ttlc = -1.f; // -1 = infinite (no lateral movement)
    if (fabsf(latVel) > 0.01f) {
        float rawTtlc = (distToBoundaryCm / 100.0f) / fabsf(latVel); // seconds
        ttlc = rawTtlc > 0 ? rawTtlc : -1.f;
    }

    // -------------------------------------------------------------------
    // STEP 5: Temporal smoothing (FR-LDW-FC: 3-frame persistence)
    // -------------------------------------------------------------------
    bool leftOk  = leftConf  >= 0.70f;
    bool rightOk = rightConf >= 0.70f;

    if (!leftOk && !rightOk) {
        lostFrameCount++;
    } else {
        lostFrameCount = 0;
    }
    bool laneVisible = (lostFrameCount < PERSIST_FRAMES);

    // -------------------------------------------------------------------
    // STEP 6: Fill output struct
    // -------------------------------------------------------------------
    out.laneVisible       = laneVisible;
    out.leftConfidence    = leftConf;
    out.rightConfidence   = rightConf;
    out.lateralOffsetCm   = rawOffsetCm;
    out.lateralVelocityMs = latVel;
    out.ttlc              = ttlc;
    out.departingLeft     = (latVel < -0.3f) && (rawOffsetCm < 0);
    out.departingRight    = (latVel >  0.3f) && (rawOffsetCm > 0);
    out.frameTimestampMs  = 0; // TODO: fill from ImageReader timestamp

    return true;
}
