#include <jni.h>
#include <android/log.h>
#include "LaneEngine.h"
#include "LkaController.h"

#define TAG "NativeBridge"
#define LOGI(...) __android_log_print(ANDROID_LOG_INFO,  TAG, __VA_ARGS__)
#define LOGE(...) __android_log_print(ANDROID_LOG_ERROR, TAG, __VA_ARGS__)

// Shared LaneData — written by nativeProcessFrame, read by all getters
static LaneData gLaneData = {};

// ===========================================================================
// AdasMainService — init / destroy
// ===========================================================================

extern "C" JNIEXPORT jboolean JNICALL
Java_com_oem_adas_AdasMainService_nativeInit(
        JNIEnv* env, jobject, jstring modelPath)
{
    const char* path = env->GetStringUTFChars(modelPath, nullptr);
    jboolean ok = (jboolean) LaneEngine::init(path);
    env->ReleaseStringUTFChars(modelPath, path);
    LOGI("nativeInit: %s", ok ? "OK" : "FAILED");
    return ok;
}

extern "C" JNIEXPORT void JNICALL
Java_com_oem_adas_AdasMainService_nativeDestroy(JNIEnv*, jobject)
{
LaneEngine::destroy();
LOGI("nativeDestroy");
}

// ===========================================================================
// LdwService — frame processing
// ===========================================================================

extern "C" JNIEXPORT jboolean JNICALL
        Java_com_oem_adas_LdwService_nativeProcessFrame(
        JNIEnv* env, jobject,
        jbyteArray yuvBytes, jint width, jint height)
{
jbyte* buf = env->GetByteArrayElements(yuvBytes, nullptr);
jboolean ok = (jboolean) LaneEngine::process(
reinterpret_cast<const uint8_t*>(buf),
(int)width, (int)height, gLaneData);
env->ReleaseByteArrayElements(yuvBytes, buf, JNI_ABORT);
return ok;
}

// ===========================================================================
// LdwService — LaneData getters (all called after nativeProcessFrame)
// ===========================================================================

extern "C" JNIEXPORT jboolean JNICALL
Java_com_oem_adas_LdwService_nativeLaneVisible(JNIEnv*, jobject)
{
    return (jboolean) gLaneData.laneVisible;
}

extern "C" JNIEXPORT jfloat JNICALL
Java_com_oem_adas_LdwService_nativeLateralOffsetCm(JNIEnv*, jobject)
{
    return (jfloat) gLaneData.lateralOffsetCm;
}

extern "C" JNIEXPORT jfloat JNICALL
Java_com_oem_adas_LdwService_nativeLateralVelocityMs(JNIEnv*, jobject)
{
    return (jfloat) gLaneData.lateralVelocityMs;
}

extern "C" JNIEXPORT jfloat JNICALL
Java_com_oem_adas_LdwService_nativeTtlc(JNIEnv*, jobject)
{
    return (jfloat) gLaneData.ttlc;
}

extern "C" JNIEXPORT jboolean JNICALL
Java_com_oem_adas_LdwService_nativeDepartingLeft(JNIEnv*, jobject)
{
    return (jboolean) gLaneData.departingLeft;
}

extern "C" JNIEXPORT jboolean JNICALL
Java_com_oem_adas_LdwService_nativeDepartingRight(JNIEnv*, jobject)
{
    return (jboolean) gLaneData.departingRight;
}

// Left and right lane confidence — used by IAdasService for HMI display
extern "C" JNIEXPORT jfloat JNICALL
Java_com_oem_adas_LdwService_nativeLeftLaneConfidence(JNIEnv*, jobject)
{
    return (jfloat) gLaneData.leftConfidence;
}

extern "C" JNIEXPORT jfloat JNICALL
Java_com_oem_adas_LdwService_nativeRightLaneConfidence(JNIEnv*, jobject)
{
    return (jfloat) gLaneData.rightConfidence;
}

// ===========================================================================
// LkaService — torque computation
// ===========================================================================

extern "C" JNIEXPORT jfloat JNICALL
        Java_com_oem_adas_LkaService_nativeComputeTorque(
        JNIEnv*, jobject,
        jfloat lateralOffsetCm,
jfloat lateralVelocityMs,
        jfloat prevTorqueNm,
jfloat dtSec)
{
return (jfloat) LkaController::computeTorque(
(float)lateralOffsetCm,
(float)lateralVelocityMs,
(float)prevTorqueNm,
(float)dtSec);
}