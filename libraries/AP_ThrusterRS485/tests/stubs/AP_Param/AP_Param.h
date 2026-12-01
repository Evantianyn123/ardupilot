#pragma once
#include <cstdint>
template<typename T> class TestParam {
public:
    T value{};
    TestParam &operator=(T v) { value = v; return *this; }
    operator T() const { return value; }
    T get() const { return value; }
};
using AP_Int8 = TestParam<int8_t>;
using AP_Int16 = TestParam<int16_t>;
using AP_Int32 = TestParam<int32_t>;
using AP_Float = TestParam<float>;
namespace AP_Param {
struct GroupInfo { int unused; };
inline void setup_object_defaults(void *, const GroupInfo *) {}
}
#define AP_GROUPINFO_FLAGS(...) {0}
#define AP_GROUPINFO(...) {0}
#define AP_GROUPEND {0}
