#pragma once

// ─────────────────────────────────────────────────────────────────────────────
// SoftSat -- the shared soft saturator, with exact first-order ADAA.
//
// Curve g(x) = x / sqrt(1 + a^2 x^2) on a normalized input x (each module
// keeps its own scaling). By default a^2 = 0.797, which meets the 7th-order
// tanh polynomial the modules used to run at |x| = 1 and stays within 0.1 dB
// of it below, so normal levels are unchanged. Past that it differs on
// purpose: the polynomial is only valid to |x| = 1, and was either clamped
// there (a hard corner, which ADAA cannot smooth when applied to the clamped
// signal) or let run to 1.314, where it folds back so louder came out quieter.
// This curve is monotonic everywhere and approaches its ceiling, 1 / a (1.12
// by default), smoothly, so no clamp is needed in front of it.
//
// The antiderivative is sqrt(1 + a^2 x^2) / a^2, and its ADAA difference
// quotient simplifies exactly to (x1 + x0) / (sqrt(1 + a^2 x1^2) + sqrt(1 + a^2 x0^2)):
// no divide by a small step, so none of the float cancellation the old
// (F(x1) - F(x0)) / (x1 - x0) form had on slow signals, and no fallback
// branch. One square root per sample, since the previous one is kept.
//
// setCeiling() lowers the ceiling (and so compresses a little earlier) where
// the gain after the stage could otherwise reach an output clamp.
// ─────────────────────────────────────────────────────────────────────────────

#include <cmath>
#include <algorithm>
#include "rack.hpp"

static constexpr float SOFT_SAT_MATCHED_A_SQUARED = 0.797f;
static constexpr float SOFT_SAT_INPUT_LIMIT       = 20.f;   // normalized; only guards the square, the curve is flat long before

struct SoftSat {
    float aSquared  = SOFT_SAT_MATCHED_A_SQUARED;
    float lastInput = 0.f, lastRoot = 1.f;

    // Ceiling as a normalized value (default 1 / sqrt(0.797), about 1.12).
    void setCeiling(float ceiling) {
        aSquared = 1.f / (ceiling * ceiling);
        reset();
    }

    // Static curve value.
    float curve(float x) const {
        x = std::min(std::max(x, -SOFT_SAT_INPUT_LIMIT), SOFT_SAT_INPUT_LIMIT);
        return x / std::sqrt(1.f + aSquared * x * x);
    }

    // Normalized in, normalized out.
    float process(float x) {
        x = std::min(std::max(x, -SOFT_SAT_INPUT_LIMIT), SOFT_SAT_INPUT_LIMIT);
        float root = std::sqrt(1.f + aSquared * x * x);
        float out  = (x + lastInput) / (root + lastRoot);
        lastInput  = x;
        lastRoot   = root;
        return out;
    }

    void reset() { lastInput = 0.f; lastRoot = 1.f; }
};

// Four lanes of SoftSat, for float_4 voice paths.
struct SoftSat4 {
    float aSquared = SOFT_SAT_MATCHED_A_SQUARED;
    rack::simd::float_4 lastInput = 0.f, lastRoot = 1.f;

    void setCeiling(float ceiling) {
        aSquared = 1.f / (ceiling * ceiling);
        reset();
    }

    rack::simd::float_4 process(rack::simd::float_4 x) {
        using rack::simd::float_4;
        x = rack::simd::clamp(x, float_4(-SOFT_SAT_INPUT_LIMIT), float_4(SOFT_SAT_INPUT_LIMIT));
        float_4 root = rack::simd::sqrt(1.f + aSquared * x * x);
        float_4 out  = (x + lastInput) / (root + lastRoot);
        lastInput = x;
        lastRoot  = root;
        return out;
    }

    void reset() { lastInput = 0.f; lastRoot = 1.f; }
};

// The drive stage several modules share (Triton, Aulos, Twang): volts times a
// drive gain, normalized by 10 V, saturated, and scaled by 6.9 back to volts
// (small-signal gain 0.69 per unit of drive), held to the 10 V rail.
static constexpr float SOFT_SAT_DRIVE_IN_SCALE  = 0.1f;
static constexpr float SOFT_SAT_DRIVE_OUT_SCALE = 6.9f;
static constexpr float SOFT_SAT_DRIVE_RAIL_V    = 10.f;

struct SoftSatDrive {
    SoftSat sat;
    float process(float inV, float driveGain) {
        float out = sat.process(inV * driveGain * SOFT_SAT_DRIVE_IN_SCALE) * SOFT_SAT_DRIVE_OUT_SCALE;
        return std::min(std::max(out, -SOFT_SAT_DRIVE_RAIL_V), SOFT_SAT_DRIVE_RAIL_V);
    }
    void reset() { sat.reset(); }
};

struct SoftSatDrive4 {
    SoftSat4 sat;
    rack::simd::float_4 process(rack::simd::float_4 inV, float driveGain) {
        using rack::simd::float_4;
        float_4 out = sat.process(inV * (driveGain * SOFT_SAT_DRIVE_IN_SCALE)) * SOFT_SAT_DRIVE_OUT_SCALE;
        return rack::simd::clamp(out, float_4(-SOFT_SAT_DRIVE_RAIL_V), float_4(SOFT_SAT_DRIVE_RAIL_V));
    }
    void reset() { sat.reset(); }
};

// ─────────────────────────────────────────────────────────────────────────────
// SoftLimiter -- an output limiter in volts: exactly linear below the knee,
// then cubic into a zero-slope ceiling at knee + 2 * width / 3 (HotPotSat's
// curve). Where SoftSat shapes the tone from the first volt, this only touches
// peaks, so it can replace a hard rail clamp without changing normal levels.
//
// The curve is x - r(x), with r zero below the knee, and first-order ADAA is
// applied to r alone, so the linear part is always the current sample and
// nothing switches at the knee (see HotPotSat). A fast peak well past the
// ceiling can overshoot it by up to half a step, so process() still clamps to
// the ceiling at the end: a corner only that overshoot ever reaches.
// ─────────────────────────────────────────────────────────────────────────────
static constexpr float SOFT_LIMIT_KNEE_V  = 8.f;
static constexpr float SOFT_LIMIT_WIDTH_V = 3.f;    // ceiling = 8 + 2 * 3 / 3 = 10 V

struct SoftLimiter {
    float knee    = SOFT_LIMIT_KNEE_V;
    float width   = SOFT_LIMIT_WIDTH_V;
    float ceiling = SOFT_LIMIT_KNEE_V + 2.f * SOFT_LIMIT_WIDTH_V / 3.f;
    float last    = 0.f;

    // r(x) = x - curve(x): cubic past the knee, then x - ceiling.
    float residual(float x) const {
        float m = fabsf(x);
        if (m <= knee) return 0.f;
        float u = m - knee;
        float r = (u >= width) ? u - 2.f * width / 3.f : u * u * u / (3.f * width * width);
        return (x < 0.f) ? -r : r;
    }
    // Antiderivative of residual() (even function).
    float residualAntiderivative(float x) const {
        float m = fabsf(x);
        if (m <= knee) return 0.f;
        float u = m - knee;
        if (u >= width) {
            float s = u - width;
            return width * width / 12.f + width / 3.f * s + 0.5f * s * s;
        }
        return u * u * u * u / (12.f * width * width);
    }

    float process(float x) {
        // Linear fast path: exact identity.
        if (fabsf(x) <= knee && fabsf(last) <= knee) { last = x; return x; }
        float step = x - last;
        float r    = (fabsf(step) > 1e-3f) ? (residualAntiderivative(x) - residualAntiderivative(last)) / step
                                           : residual(0.5f * (x + last));
        last = x;
        return std::min(std::max(x - r, -ceiling), ceiling);
    }
    void reset() { last = 0.f; }
};

// Four lanes of SoftLimiter. Branchless; below the knee r and its
// antiderivative are both zero, so the result is exactly x there too.
struct SoftLimiter4 {
    rack::simd::float_4 last = 0.f;

    rack::simd::float_4 process(rack::simd::float_4 x) {
        using rack::simd::float_4;
        const float knee = SOFT_LIMIT_KNEE_V, width = SOFT_LIMIT_WIDTH_V;
        const float ceiling = knee + 2.f * width / 3.f, invW2 = 1.f / (width * width);
        auto residual = [&](float_4 v) {
            float_4 u = rack::simd::fmax(rack::simd::fabs(v) - knee, 0.f);
            float_4 r = rack::simd::ifelse(u >= width, u - 2.f * width / 3.f, u * u * u * (invW2 / 3.f));
            return rack::simd::ifelse(v < 0.f, -r, r);
        };
        auto antiderivative = [&](float_4 v) {
            float_4 u = rack::simd::fmax(rack::simd::fabs(v) - knee, 0.f);
            float_4 s = u - width;
            return rack::simd::ifelse(u >= width, width * width / 12.f + width / 3.f * s + 0.5f * s * s,
                                      u * u * u * u * (invW2 / 12.f));
        };
        float_4 step  = x - last;
        float_4 large = rack::simd::fabs(step) > 1e-3f;
        float_4 safe  = rack::simd::ifelse(large, step, 1.f);
        float_4 r     = rack::simd::ifelse(large, (antiderivative(x) - antiderivative(last)) / safe,
                                           residual(0.5f * (x + last)));
        last = x;
        return rack::simd::clamp(x - r, float_4(-ceiling), float_4(ceiling));
    }
    void reset() { last = 0.f; }
};
