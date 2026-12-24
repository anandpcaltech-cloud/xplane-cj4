#include "publisher.h"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace cj4::plugin {
namespace {

const Variable& variable(void* refcon) {
    return *static_cast<const Variable*>(refcon);
}

double readDouble(void* refcon) {
    return variable(refcon).get();
}
float readFloat(void* refcon) {
    return static_cast<float>(variable(refcon).get());
}
int readInt(void* refcon) {
    return static_cast<int>(variable(refcon).get());
}

// Other plugins may write anything; a value that is not finite would spread through the model.
void writeDouble(void* refcon, double value) {
    if (std::isfinite(value) && std::abs(value) < 1e9) variable(refcon).set(value);
}
void writeFloat(void* refcon, float value) {
    writeDouble(refcon, value);
}
void writeInt(void* refcon, int value) {
    writeDouble(refcon, value);
}

int readText(void* refcon, void* out, int offset, int max) {
    const std::string text = variable(refcon).text();
    const int size = static_cast<int>(text.size());
    if (out == nullptr) return size;
    if (offset < 0 || max <= 0 || offset >= size) return 0;
    const int count = std::min(max, size - offset);
    std::memcpy(out, text.data() + offset, static_cast<std::size_t>(count));
    return count;
}

XPLMDataRef publish(const Variable& v) {
    // The accessor interface takes void*, but these callbacks never change the Variable itself.
    void* refcon = const_cast<Variable*>(&v);
    if (v.kind == Variable::Kind::kText) {
        return XPLMRegisterDataAccessor(v.name.c_str(), xplmType_Data, 0, nullptr, nullptr, nullptr,
                                        nullptr, nullptr, nullptr, nullptr, nullptr, nullptr,
                                        nullptr, readText, nullptr, refcon, nullptr);
    }
    const int types = xplmType_Int | xplmType_Float | xplmType_Double;
    const bool w = v.writable;
    return XPLMRegisterDataAccessor(
        v.name.c_str(), types, w ? 1 : 0, readInt, w ? writeInt : nullptr, readFloat,
        w ? writeFloat : nullptr, readDouble, w ? writeDouble : nullptr, nullptr, nullptr, nullptr,
        nullptr, nullptr, nullptr, refcon, w ? refcon : nullptr);
}

}  // namespace

Publisher::Publisher(const Registry& registry) {
    accessors_.reserve(registry.all().size());
    for (const Variable& v : registry.all()) accessors_.push_back(publish(v));
}

Publisher::~Publisher() {
    for (XPLMDataRef ref : accessors_) XPLMUnregisterDataAccessor(ref);
}

}  // namespace cj4::plugin
