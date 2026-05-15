// interface IAdasService { void enable(boolean v); }

// IAdasService.aidl
// Binder IPC interface — allows HMI, diagnostic apps, and system services
// to communicate with AdasMainService over Android Binder.
// Location: src/aidl/com/oem/adas/IAdasService.aidl

package com.oem.adas;

interface IAdasService {

    // -----------------------------------------------------------------------
    // LDW
    // -----------------------------------------------------------------------

    /** Returns current LDW state: 0=UNAVAILABLE, 1=ACTIVE, 2=DEGRADED, 3=SUPPRESSED */
    int getLdwState();

    /** Enable or disable LDW (user toggle from HMI) */
    void setLdwEnabled(boolean enabled);

    /** Returns true if LDW is currently user-enabled */
    boolean isLdwEnabled();

    // -----------------------------------------------------------------------
    // LKA
    // -----------------------------------------------------------------------

    /** Returns current LKA state: 0=STANDBY, 1=ACTIVE, 2=CORRECTING,
        3=OVERRIDE, 4=DEGRADED, 5=UNAVAILABLE */
    int getLkaState();

    /** Enable or disable LKA (user toggle from HMI) */
    void setLkaEnabled(boolean enabled);

    /** Returns true if LKA is currently user-enabled */
    boolean isLkaEnabled();

    // -----------------------------------------------------------------------
    // Live lane data (per-frame values for HMI / debug display)
    // -----------------------------------------------------------------------

    /** Lateral offset from lane center in cm. Positive = right of center */
    float getLateralOffsetCm();

    /** Lateral velocity toward boundary in m/s */
    float getLateralVelocityMs();

    /** Time-To-Lane-Crossing in seconds. -1 = infinite (no lateral movement) */
    float getTtlc();

    /** True if vehicle is departing the left boundary */
    boolean isDepartingLeft();

    /** True if vehicle is departing the right boundary */
    boolean isDepartingRight();

    /** Left lane boundary detection confidence 0.0 - 1.0 */
    float getLeftLaneConfidence();

    /** Right lane boundary detection confidence 0.0 - 1.0 */
    float getRightLaneConfidence();

    // -----------------------------------------------------------------------
    // Performance metrics (for PR-PERF-* requirements)
    // -----------------------------------------------------------------------

    /** Camera frames per second currently being processed */
    int getCameraFps();

    /** LDW alert latency in ms */
    int getLdwAlertLatencyMs();

    /** LKA torque command latency in ms */
    int getLkaLatencyMs();

    // -----------------------------------------------------------------------
    // Diagnostics
    // -----------------------------------------------------------------------

    /** Returns the last active DTC code string, or empty string if none */
    String getActiveDtc();

    /** Clears the active DTC — only call after fault is confirmed resolved */
    void clearDtc();

    /** Returns full diagnostic log as a JSON string for export */
    String exportDiagnosticLog();
}
