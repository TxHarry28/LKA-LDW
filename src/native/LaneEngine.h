// struct LaneResult { float offset; float vel; float ttlc; };

#pragma once
#include <cstdint>

// Output structure filled by LaneEngine::process() on every camera frame.
// Java reads these fields via NativeBridge JNI getters.
struct LaneData {
    // Lane detection
    bool  laneVisible;          // true if at least one boundary has confidence >= 0.7
    float leftConfidence;       // 0.0 – 1.0
    float rightConfidence;      // 0.0 – 1.0
    float lateralOffsetCm;      // positive = right of center, negative = left
    float lateralVelocityMs;    // m/s toward boundary (positive = departing)
    float ttlc;                 // Time-To-Lane-Crossing in seconds (-1 = infinite/invalid)

    // Departure flags
    bool  departingLeft;
    bool  departingRight;

    // Timestamp of the camera frame that produced this output (ms since boot)
    int64_t frameTimestampMs;
};

class LaneEngine {
public:
    // Called once at service startup — loads and validates the TFLite model
    static bool init(const char* modelPath);

    // Called every camera frame. Fills `out` and returns true on success.
    // `yuvData`  — raw YUV_420_888 frame bytes from Camera2 ImageReader
    // `width`, `height` — frame dimensions
    static bool process(const uint8_t* yuvData, int width, int height, LaneData& out);

    // Release model resources
    static void destroy();
};