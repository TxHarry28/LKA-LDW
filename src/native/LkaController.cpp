// extern "C" float compute_torque(float o,float v){ float t=0.02f*o+0.8f*v; if(t>3)t=3; if(t<-3)t=-3; return t; }

#include "LkaController.h"
#include <cmath>
#include <algorithm>

// Gains — load from adas_config.json in production (FR-LKA-02)
static constexpr float K1 = 0.05f; // offset gain (Nm per cm)
static constexpr float K2 = 0.10f; // velocity gain (Nm per m/s)

// Hard limits per FRD
static constexpr float MAX_TORQUE_NM   = 3.0f;  // FR-LKA-04
static constexpr float MAX_RAMP_RATE   = 1.5f;  // Nm/s (FR-LKA-05)

float LkaController::computeTorque(
        float lateralOffsetCm,
        float lateralVelocityMs,
        float prevTorqueNm,
        float dtSec) {

    // Proportional + derivative control (FR-LKA-02)
    float desired = (K1 * lateralOffsetCm) + (K2 * lateralVelocityMs);

    // Clamp to ±3 Nm hard limit (FR-LKA-04)
    desired = std::max(-MAX_TORQUE_NM, std::min(MAX_TORQUE_NM, desired));

    // Ramp limiting: torque change ≤ 1.5 Nm/s (FR-LKA-05)
    float maxDelta = MAX_RAMP_RATE * dtSec;
    float delta    = desired - prevTorqueNm;
    delta = std::max(-maxDelta, std::min(maxDelta, delta));

    return prevTorqueNm + delta;
}