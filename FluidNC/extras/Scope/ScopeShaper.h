// GPL-3.0-or-later. The same integer pipeline runs on the host and on ESP32.
#pragma once
#include <stdint.h>
#include <math.h>
#include <string.h>

namespace ScopeIS {
constexpr unsigned Hz = 25000, Size = 2048, MaxTaps = 5;
constexpr int Unit = 1 << 14, Gain = 1 << 15;
constexpr int Scale = Unit * Gain;
struct Kernel {
    uint16_t count, delay[MaxTaps], weight[MaxTaps];
};
struct Profile {
    Kernel axis[3];
    unsigned tail;
};

// V1,n,t0,w0,...,n,t0,w0,...   delays in 40 us samples; weights in Q15.
// A common shift aligns X/Y centres of mass. Z only gets that pure delay.
inline bool parse(const char* p, Profile& result) {
    if (strncmp(p, "V1,", 3)) return false;
    p += 3;
    auto number = [&p](unsigned limit, char separator, uint16_t& dst) {
        if (*p < '0' || *p > '9') return false;
        unsigned v = 0;
        do {
            v = v * 10 + (*p++ - '0');
            if (v > limit) return false;
        } while (*p >= '0' && *p <= '9');
        dst = uint16_t(v);
        return *p++ == separator;
    };
    Profile a {};
    unsigned center[2] {};
    for (unsigned i = 0; i < 2; ++i) {
        Kernel& k = a.axis[i];
        if (!number(MaxTaps, ',', k.count) || !k.count) return false;
        unsigned sum = 0;
        for (unsigned j = 0; j < k.count; ++j) {
            if (!number(Size - 1, ',', k.delay[j]) ||
                (j ? k.delay[j] <= k.delay[j-1] : k.delay[j] != 0) ||
                !number(Gain, i == 1 && j + 1 == k.count ? '\0' : ',', k.weight[j]) ||
                !k.weight[j]) return false;
            sum += k.weight[j];
            center[i] += unsigned(k.weight[j]) * k.delay[j];
        }
        if (sum != Gain) return false;
        center[i] = (center[i] + Gain / 2) / Gain;
    }
    unsigned common = center[0] > center[1] ? center[0] : center[1];
    for (unsigned i = 0; i < 2; ++i) {
        Kernel& k = a.axis[i];
        for (unsigned j = 0; j < k.count; ++j) {
            unsigned aligned = k.delay[j] + common - center[i];
            if (aligned >= Size) return false;
            k.delay[j] = uint16_t(aligned);
            if (k.delay[j] > a.tail) a.tail = k.delay[j];
        }
    }
    if (!a.tail) return false;
    a.axis[2] = {1, {uint16_t(common)}, {Gain}};
    result = a;
    return true;
}

// Prepare fractional motor travel before interrupt time. Subtract rounded
// absolute endpoints, never independently round individual segment lengths.
struct Segment {
    uint32_t ticks;
    int32_t base[3], remainder[3];
    void prepare(double seconds, double from, double to, uint32_t events,
                 const uint32_t* steps, unsigned directions, double& timeError) {
        double ideal = seconds * Hz + timeError;
        ticks = ideal < 1 ? 1 : uint32_t(ideal + 0.5);
        int32_t d[3];
        for (unsigned i = 0; i < 3; ++i) {
            double ratio = double(steps[i]) * Unit / events;
            d[i] = int32_t(llround(from * ratio) - llround(to * ratio));
            if (directions & (1u << i)) d[i] = -d[i];
            unsigned minimum = (unsigned(d[i] < 0 ? -d[i] : d[i]) + Unit - 1) / Unit;
            if (ticks < minimum) ticks = minimum;
        }
        timeError = ideal - ticks;
        if (timeError < -0.5) timeError = 0; // Don't repay a step-rate limit later.
        for (unsigned i = 0; i < 3; ++i) {
            base[i] = d[i] / int32_t(ticks);
            remainder[i] = d[i] % int32_t(ticks);
        }
    }
};

#if defined(__GNUC__)
#define SCOPE_INLINE inline __attribute__((always_inline))
#else
#define SCOPE_INLINE inline
#endif
struct Filter {
    int16_t history[Size][3];
    int32_t phase[3], error[3];
    unsigned write, left, pending;
    uint8_t dir;

    void clear() { memset(this, 0, sizeof(*this)); }
    // Each tick contributes <= 1 step per motor. Positive unity-sum
    // coefficients bound both the FIR output and the signed phase accumulator.
    // Pass nullptr until pending is zero before announcing a normal stop.
    SCOPE_INLINE uint8_t tick(const Profile& config, const Segment* input) {
        if (input) {
            if (!left) {
                left = input->ticks;
                error[0] = error[1] = error[2] = 0;
            }
            --left;
            pending = config.tail;
        } else {
            --pending;
        }
        uint8_t mask = 0;
        for (unsigned i = 0; i < 3; ++i) {
            int v = 0;
            if (input) {
                v = input->base[i];
                error[i] += input->remainder[i];
                if (error[i] >= int32_t(input->ticks)) {
                    error[i] -= int32_t(input->ticks);
                    ++v;
                } else if (error[i] <= -int32_t(input->ticks)) {
                    error[i] += int32_t(input->ticks);
                    --v;
                }
            }
            history[write][i] = int16_t(v);
            const Kernel& k = config.axis[i];
            int32_t acc = phase[i];
            for (unsigned j = 0; j < k.count; ++j)
                acc += history[(write - k.delay[j]) & (Size - 1)][i] * k.weight[j];
            const uint8_t bit = uint8_t(1u << i);
            if (acc >= Scale / 2) {
                acc -= Scale;
                mask |= bit;
                dir &= ~bit;
            } else if (acc < -Scale / 2) {
                acc += Scale;
                mask |= bit;
                dir |= bit;
            }
            phase[i] = acc;
        }
        write = (write + 1) & (Size - 1);
        return mask;
    }
};
#undef SCOPE_INLINE
extern Profile profile;
void resetFilter();
} // namespace ScopeIS
