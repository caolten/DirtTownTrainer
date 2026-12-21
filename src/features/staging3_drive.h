#pragma once
#include <cstdint>
#include <cmath>
#include <cstring>

// Only for the staging3 builds. The format-2 machine owns a shared spec, not
// a stock vehicle controller. Read individual fields so an inaccessible
// neighbouring page never hides a valid end-of-structure drive.
namespace staging3_drive {
struct Layout {
    const char* id;
    uintptr_t specSlot, ready;                       // machine -> spec, the spec's ready byte
    uintptr_t steer, rate, torque, brake, speed, diff, ratio, peak;
};
// a6b08be93651: the spec grew 0x120 bytes from +0x810 (0x170 from +0x1B40), the machine 0x40 before its slot
constexpr Layout kLayouts[] = {
    { "2d4db417ddf2", 0x1930, 0x1b80, 0xbc0, 0xbc4, 0xfc, 0xbc8, 0xbcc, 0x1e0, 0x1e4, 0xbe8 },
    { "a6b08be93651", 0x1970, 0x1cf0, 0xce0, 0xce4, 0xfc, 0xce8, 0xcec, 0x1e0, 0x1e4, 0xd08 },
    // 8bc760ee0dcf: same spec shape as a6. lookup() rejects a slot that does not read as a road drive.
    { "8bc760ee0dcf", 0x1970, 0x1cf0, 0xce0, 0xce4, 0xfc, 0xce8, 0xcec, 0x1e0, 0x1e4, 0xd08 },
};
inline const Layout* layout(const char* id) {
    for (const auto& l : kLayouts) if (id && !strcmp(id, l.id)) return &l;
    return nullptr;
}
template<class Reader>
uintptr_t current(const Layout* L, uintptr_t machine, Reader read) {
    uintptr_t p = 0;
    unsigned char ready = 0;
    if (!L || !read(machine + L->specSlot, p) || p < 0x10000 || p > 0x7fffffff0000ull || p % 8 ||
        !read(p + L->ready, ready) || ready != 1) return 0;
    return p;
}
template<class Reader>
uintptr_t lookup(const Layout* L, uintptr_t machine, Reader read) {
    const uintptr_t p = current(L, machine, read);
    if (!p) return 0;
    float steer, rate, power, stop, top, diff, ratio, peak;
    if (!read(p + L->steer, steer) || !read(p + L->rate, rate) || !read(p + L->torque, power) ||
        !read(p + L->brake, stop) || !read(p + L->speed, top) || !read(p + L->diff, diff) ||
        !read(p + L->ratio, ratio) || !read(p + L->peak, peak)) return 0;
    // Stationary hydraulic auxiliaries and free-standing trailers also
    // declare road_drive. Do not turn their 1 Nm dolly into a powered axle.
    if (!(steer > 0 && steer <= 60 && rate > 0 && rate <= 20 && power >= 50 && power <= 100000 &&
          stop > 0 && stop <= 200000 && top > 0 && top <= 60 && diff > 0 && diff <= 200 &&
          ratio >= 0 && ratio <= 10 && peak > 0 && peak < 1)) return 0;
    return p;
}
}
