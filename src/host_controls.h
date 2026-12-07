#pragma once

#include <cstdint>
#include <cstring>

#include "alchemy/surface/pager.h"
#include "control_state.h"
#include "hardware.h"
#include "jack_routing.h"

namespace capicola::host_controls {

inline bool ReadNorm(uint16_t offset, const uint8_t* data, uint16_t size,
                     unsigned cells, unsigned& cell, float& value)
{
    if (offset % sizeof(float) || size != sizeof(float)) return false;
    cell = offset / sizeof(float);
    if (cell >= cells) return false;
    std::memcpy(&value, data, sizeof(value));
    return value >= 0.0f && value <= 1.0f;
}

inline bool SetPager(alchemy::Pager& pager, uint16_t offset,
                     const uint8_t* data, uint16_t size, const float* phys,
                     bool overlayOpen, uint8_t heldPage, float* heldNorm)
{
    unsigned cell;
    float value;
    if (!ReadNorm(offset, data, size, pager.NumPages() * pager.NumPots(), cell, value))
        return false;
    const uint8_t page = cell / pager.NumPots();
    const uint8_t pot  = cell % pager.NumPots();
    pager.SetStored(page, pot, value, phys);
    // The B3 pages reassert this snapshot every frame.
    if (overlayOpen && page == heldPage) heldNorm[pot] = pager.Stored(page, pot);
    return true;
}

inline bool SetRouting(uint8_t* zones, bool* caught, uint8_t numSources,
                       uint16_t offset, const uint8_t* data, uint16_t size)
{
    if (size != 1 || offset >= NUM_POTS || data[0] >= numSources) return false;
    zones[offset] = data[0];
    caught[offset] = false;
    return true;
}

inline bool SetSecondary(alchemy::PotState* states, alchemy::PotState& band,
                         uint16_t offset, const uint8_t* data, uint16_t size,
                         const float* phys)
{
    unsigned pot;
    float value;
    if (!ReadNorm(offset, data, size, NUM_POTS, pot, value)) return false;
    // Secondary P6 is also the Feedback page's P5.
    if (pot == 5)
    {
        band.stored = value;
        alchemy::InitCatch(band, phys[kFbTonePot]);
        states[pot].stored = band.stored;
    }
    else
    {
        states[pot].stored = value;
        alchemy::InitCatch(states[pot], phys[pot]);
    }
    return true;
}

// A Feedback or Mod page field: P1..P5 are norms, then one byte, the page's mod source. fbTone is the pot
// that is the control Secondary P6 holds (the Feedback page's P5), or NUM_POTS on a page without one.
// A wheel's byte (Engine Settings' stereo mode): the value, and its wheel decoupled until the knob finds it.
inline bool SetWheel(uint8_t& value, bool& caught, uint8_t count, const uint8_t* data, uint16_t size)
{
    if (size != 1 || data[0] >= count) return false;
    value  = data[0];
    caught = false;
    return true;
}

inline bool SetModPage(alchemy::PotState* states, const bool* enabled, uint8_t& source, bool& sourceCaught,
                       uint8_t numSources, alchemy::PotState* secondary, unsigned fbTone,
                       uint16_t offset, const uint8_t* data, uint16_t size,
                       const float* phys)
{
    if (offset == kPageKnobs * sizeof(float))
    {
        if (size != 1 || data[0] >= numSources) return false;
        source       = data[0];
        sourceCaught = false;
        return true;
    }
    unsigned pot;
    float value;
    if (!ReadNorm(offset, data, size, kPageKnobs, pot, value) || !enabled[pot]) return false;
    if (pot == fbTone)
        return SetSecondary(secondary, states[fbTone], 5 * sizeof(float), data, size, phys);
    states[pot].stored = value;
    alchemy::InitCatch(states[pot], phys[pot]);
    return true;
}

/* Options bytes: [0] snap target, [1..6] each jack's function, [7] the output
 * follower among the wheel's sources. */
inline bool SetOptions(uint8_t& snap, jacks::Options& options, bool* routeCaught,
                       uint16_t offset, const uint8_t* data, uint16_t size)
{
    if (size != 1 || offset > jacks::kBytes) return false;
    const uint8_t value = data[0];
    if (offset == 0)
    {
        if (value > 1) return false;
        snap = value;
        return true;
    }
    if (offset <= jacks::kNumJacks)
    {
        if (value >= jacks::kNumFunctions) return false;
        options.function[offset - 1] = value;
    }
    else
    {
        if (value > 1) return false;
        options.outFollower = value != 0;
    }
    // Changing the source wheel also changes its pickup zones.
    for (uint8_t p = 0; p < NUM_POTS; ++p) routeCaught[p] = false;
    return true;
}

} // namespace capicola::host_controls
