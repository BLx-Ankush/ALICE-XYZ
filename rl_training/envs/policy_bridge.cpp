// Host-only ABI for virtual testing of the exact float32 firmware headers.
#include "upper_policy_runner.h"
#include "stewart_ik.h"

extern "C" {
__declspec(dllexport) void loco(const float *x, float *y, float ramp) {
    alice::locomotion(x, y, ramp);
}
__declspec(dllexport) void gaze(const float *x, float *y) {
    alice::gaze(x, y);
}
__declspec(dllexport) void arms(const float *x, float *y) {
    alice::upper(x, y);
}
__declspec(dllexport) int ik(const float *x, float *y) {
    return alice::stewart(x, y);
}
}
