#pragma once

class LkaController {
public:
    // Computes clamped, ramped corrective torque (Nm).
    // lateralOffsetCm  — current offset from lane center
    // lateralVelocityMs — departure rate (m/s)
    // prevTorqueNm      — last commanded torque (for ramp limiting)
    // dtSec             — time since last call in seconds (typically 0.033 at 30 FPS)
    static float computeTorque(
            float lateralOffsetCm,
            float lateralVelocityMs,
            float prevTorqueNm,
            float dtSec);
};