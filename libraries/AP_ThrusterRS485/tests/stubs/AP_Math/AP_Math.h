#pragma once
#include <cmath>
#include <cstdint>
#include <cstring>
#define MAX(a, b) (((a) > (b)) ? (a) : (b))
inline float constrain_float(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
inline int16_t constrain_int16(int32_t v, int16_t lo, int16_t hi) { return v < lo ? lo : (v > hi ? hi : v); }
