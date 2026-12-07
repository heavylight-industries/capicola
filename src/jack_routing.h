/**
 * @file jack_routing.h
 * @brief What each CV jack does — the pure decision, no hardware.
 *
 * Six jacks, J3..J8 (Trig In, CV In, Trig 1, Env 1, Trig 2, Env 2 as printed), each independently assigned one
 * Function (Hermetic's model, PR 6): a CV input straight to one Primary knob, a slice trigger input, or an output
 * carrying any of the follower signals. On top of that (heavylight, 1.3) a jack can be a source on the routing wheel,
 * where every knob picks it and sets its own depth, and the outputs include CONT and PULS.
 *
 * Out of the box the jacks are 1.3's: Trig In slices, CV In is a wheel source, Trig 1 the slice triggers, Env 1 the
 * input envelope (TKEO), Trig 2 the contour (CONT) and Env 2 the pulses (PULS). The 6pm pips never follow any of
 * this — they always show the followers.
 *
 * A corrupt preset byte falls back to that jack's default.
 *
 * main.cpp applies this to the hardware; tests/host checks it, so the logic that ships is the logic that is tested.
 */

#pragma once

#include <cmath>
#include <cstdint>

namespace jacks {

/* What a jack can do. Byte values are stored in presets and are the programmer's enum indices, so their order is
 * the order of the programmer's list: the inputs, then the outputs from the input's side, then the same four from
 * the output follower's (heavylight, 2026-12-06; kSchemaHash went with it). Append only from here. */
enum Function : uint8_t
{
    kPitch = 0, kStretch, kThreshold, kGrainSize, kQuality, kFeedback,   // CV in, straight to that knob
    kWheelSource,                                                        // CV in, a source on the routing wheel
    kSlice,                                                              // trigger in: a slice on every rising edge
    kInputEnvelope,                                                      // out: the input follower's envelope
    kSliceTrigger,                                                       // out: a pulse per slice
    kInputContour,                                                       // out: CONT (lib/Contour.h)
    kInputPulses,                                                        // out: PULS (lib/Pulse.h)
    kOutputEnvelope,                                                     // out: the output follower's envelope
    kOutputTransient,                                                    // out: a pulse per kept output transient
    kOutputContour,
    kOutputPulses,
    kNumFunctions
};

enum Jack : uint8_t { kJ3 = 0, kJ4, kJ5, kJ6, kJ7, kJ8, kNumJacks };
constexpr uint8_t  kNumDestinations = 6;
constexpr uint8_t  kBytes      = kNumJacks + 1;
constexpr uint32_t kSchemaHash = 0x4a41434du;
constexpr float    kTrigVolts  = 5.0f;   // a high trigger
constexpr float    kEnvVolts   = 5.0f;   // envelope full scale (0..1 → 0..5 V)

struct Options
{
    uint8_t function[kNumJacks] = {
        kSlice, kWheelSource, kSliceTrigger, kInputEnvelope, kInputContour, kInputPulses,
    };
    bool outFollower = false;   // the output follower's signals among the wheel's sources
};

inline bool operator==(const Options& a, const Options& b)
{
    for (uint8_t j = 0; j < kNumJacks; ++j)
        if (a.function[j] != b.function[j]) return false;
    return a.outFollower == b.outFollower;
}
inline bool operator!=(const Options& a, const Options& b) { return !(a == b); }

inline uint8_t FunctionAt(const Options& o, uint8_t jack)
{
    return o.function[jack] < kNumFunctions ? o.function[jack] : Options{}.function[jack];
}
inline bool IsCvInput(uint8_t f)     { return f < kNumDestinations; }
inline bool IsOutput(uint8_t f)      { return f >= kInputEnvelope && f <= kOutputPulses; }
inline bool IsWheelSource(uint8_t f) { return f == kWheelSource; }

/* Preset bytes: one function per jack, then the output-follower flag. */
inline void Encode(const Options& o, uint8_t* out)
{
    for (uint8_t j = 0; j < kNumJacks; ++j) out[j] = FunctionAt(o, j);
    out[kNumJacks] = o.outFollower ? 1 : 0;
}
inline Options Decode(const uint8_t* in)
{
    Options o;
    for (uint8_t j = 0; j < kNumJacks; ++j)
        if (in[j] < kNumFunctions) o.function[j] = in[j];
    o.outFollower = in[kNumJacks] == 1;
    return o;
}

/* The live follower signals, sampled at the control rate. */
struct Signals
{
    bool  inTrig  = false;   // slice pulse currently high
    bool  outTrig = false;   // output-follower pulse currently high
    float inEnv   = 0.0f;    // 0..1
    float outEnv  = 0.0f;    // 0..1
    float inCont  = 0.0f;    // 0..1; -1..1 once the hits are folded (Mod Fold)
    float outCont = 0.0f;
    float inPuls  = 0.0f;
    float outPuls = 0.0f;
};

/* Per jack: driven as an output, and if so at what voltage. */
struct Plan
{
    bool  output[kNumJacks] = {};
    float volts [kNumJacks] = {};
};

inline float EnvelopeVolts(float e)
{
    if (!std::isfinite(e)) return 0.0f;
    return (e < 0.0f ? 0.0f : e > 1.0f ? 1.0f : e) * kEnvVolts;
}

/* A contour or the pulses: an envelope's 0..5 V as they are, and down to -5 V where folding takes them negative. */
inline float BipolarVolts(float v)
{
    if (!std::isfinite(v)) return 0.0f;
    return (v < -1.0f ? -1.0f : v > 1.0f ? 1.0f : v) * kEnvVolts;
}

inline Plan Route(const Options& o, const Signals& s)
{
    Plan p;
    for (uint8_t j = 0; j < kNumJacks; ++j)
    {
        const uint8_t f = FunctionAt(o, j);
        p.output[j] = IsOutput(f);
        switch (f)
        {
            case kInputEnvelope:   p.volts[j] = EnvelopeVolts(s.inEnv);  break;
            case kOutputEnvelope:  p.volts[j] = EnvelopeVolts(s.outEnv); break;
            case kSliceTrigger:    p.volts[j] = s.inTrig  ? kTrigVolts : 0.0f; break;
            case kOutputTransient: p.volts[j] = s.outTrig ? kTrigVolts : 0.0f; break;
            case kInputContour:    p.volts[j] = BipolarVolts(s.inCont);  break;
            case kOutputContour:   p.volts[j] = BipolarVolts(s.outCont); break;
            case kInputPulses:     p.volts[j] = BipolarVolts(s.inPuls);  break;
            case kOutputPulses:    p.volts[j] = BipolarVolts(s.outPuls); break;
            default: break;
        }
    }
    return p;
}

/** Sum calibrated jack voltages by destination. Five volts spans the full
 * parameter range. Do not clip individual inputs before they can cancel. */
inline void CvInputs(const Options& o, const float* volts, float* destinations)
{
    for (uint8_t p = 0; p < kNumDestinations; ++p) destinations[p] = 0.0f;
    for (uint8_t j = 0; j < kNumJacks; ++j)
    {
        const uint8_t f = FunctionAt(o, j);
        if (!IsCvInput(f) || !std::isfinite(volts[j])) continue;
        destinations[f] += volts[j] / 5.0f;
    }
}

/** A Schmitt edge detector for every slice input. Entering Slice waits for a
 * low level, so a held gate or the jack's previous output cannot fire it. */
class SliceInputs
{
  public:
    bool Poll(const Options& o, const float* volts, const bool* inputReady)
    {
        bool fired = false;
        for (uint8_t j = 0; j < kNumJacks; ++j)
        {
            const bool enabled = FunctionAt(o, j) == kSlice && inputReady[j]
                                 && std::isfinite(volts[j]);
            const float level = volts[j];
            if (!enabled || !active_[j])
                armed_[j] = enabled && level < 1.0f;
            else if (armed_[j] && level > 2.0f)
            {
                armed_[j] = false;
                fired = true;
            }
            else if (level < 1.0f)
                armed_[j] = true;
            active_[j] = enabled;
        }
        return fired;
    }
  private:
    bool active_[kNumJacks] = {};
    bool armed_[kNumJacks] = {};
};

/** Stage all six DAC targets, latch the shared DAC once, then connect new
 * outputs. Failed writes and direction changes are retried on the next poll.
 * Board is AlchemyLabV2 in firmware and a recording fake in host tests. */
class OutputDriver
{
  public:
    bool InputReady(uint8_t j) const { return input_ready_[j]; }

    template <typename Board>
    void ReadInputs(Board& hw, float* volts, bool* ready = nullptr) const
    {
        for (uint8_t j = 0; j < kNumJacks; ++j)
        {
            const bool input = input_ready_[j] && !hw.cv_jacks[j].IsCvOutput();
            // Value() is raw ADC normalization, not a calibrated voltage.
            volts[j] = input ? hw.cv_jacks[j].Volts() : 0.0f;
            if (ready) ready[j] = input;
        }
    }

    template <typename Board>
    void Apply(Board& hw, const Plan& p)
    {
        bool staged[kNumJacks] = {};
        for (uint8_t j = 0; j < kNumJacks; ++j)
        {
            auto& jack = hw.cv_jacks[j];
            if (!p.output[j])
            {
                valid_[j] = false;
                const bool was_output = jack.IsCvOutput();
                if (was_output) jack.DisableCvOutput();
                input_ready_[j] = !was_output && !jack.IsCvOutput();
                continue;
            }
            input_ready_[j] = false;
            /* Write only on a real change (a trigger edge is 5 V). Env 2 streams, as it always has. */
            if (j != kJ8 && valid_[j] && jack.IsCvOutput() && std::fabs(p.volts[j] - written_[j]) <= 0.02f)
                continue;
            // A failed shared-DAC latch leaves the staged shadow pending.
            // Force the next poll to replace it even if the target returns
            // to the last successfully written value.
            valid_[j] = false;
            staged[j] = jack.StageVolts(p.volts[j]);
        }
        if (!hw.FlushCvOutputs()) return;
        for (uint8_t j = 0; j < kNumJacks; ++j)
        {
            if (!staged[j]) continue;
            written_[j] = p.volts[j];
            valid_[j] = true;
            if (!hw.cv_jacks[j].IsCvOutput()) hw.cv_jacks[j].EnableCvOutput();
        }
    }
  private:
    float written_[kNumJacks] = {};
    bool valid_[kNumJacks] = {};
    bool input_ready_[kNumJacks] = {};
};

} // namespace jacks
