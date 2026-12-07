#pragma once

#include "alchemy/control/pot_catch.h"
#include "hardware.h"

namespace capicola {

/* The Feedback page's pot for the feedback bandpass (P5), whose value is Secondary P6's. */
constexpr unsigned kFbTonePot = 4;
/* The Feedback and Mod pages store their P1..P5 as norms, then one byte: the page's mod source. */
constexpr unsigned kPageKnobs = 5;

inline void RearmSettings(alchemy::PotState* secondary, const bool* secEnabled,
                          alchemy::PotState* feedback, const bool* fbEnabled,
                          const float* phys, bool secondaryOpen, bool feedbackOpen)
{
    // Feedback P5 and the serialized Engine P6 represent the same control.
    feedback[kFbTonePot].stored = secondary[5].stored;
    for (uint8_t p = 0; p < NUM_POTS; ++p)
    {
        if (secondaryOpen && secEnabled[p]) alchemy::InitCatch(secondary[p], phys[p]);
        if (feedbackOpen && fbEnabled[p]) alchemy::InitCatch(feedback[p], phys[p]);
    }
    if (feedbackOpen) secondary[5].stored = feedback[kFbTonePot].stored;
}

} // namespace capicola
