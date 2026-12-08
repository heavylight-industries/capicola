#include <atomic>
#include <cmath>
#include <cstdio>
#include <thread>
#include "audio_engine.h"

int main()
{
    AlchemyLabAudio::AudioEngine engine;
    engine.Init();
    engine.SetTransientThreshold(1.0e9f); // Isolate forced slices.
    engine.SetSlicePitch(0.7f);
    engine.SetSliceStretch(0.2f);
    engine.SetGrainSize(256);
    float input[64] = {}, left[64], right[64];
    engine.ProcessBlock(input, input, left, right, 64); // Enter LIVE_EFFECT.
    std::atomic<bool> stop{false};
    std::atomic<unsigned> requests{0};
    std::thread control([&] {
        while (!stop.load(std::memory_order_acquire))
        {
            engine.TriggerSlice();
            requests.fetch_add(1, std::memory_order_relaxed);
            std::this_thread::yield();
        }
    });
    unsigned mismatches = 0;
    for (int block = 0; block < 1200; ++block)
    {
        for (int i = 0; i < 64; ++i)
            input[i] = 0.6f * std::sin((block * 64 + i) * 0.029f);
        engine.ProcessBlock(input, input, left, right, 64);
        for (int i = 0; i < 64; ++i)
            if (left[i] != right[i]) ++mismatches;
    }
    stop.store(true, std::memory_order_release);
    control.join();
    std::printf("%u concurrent slice requests, %u stereo sample mismatches\n",
                requests.load(), mismatches);

    /* The stereo modes, on two different channels. A change between the L/R modes and the mid/side ones fades
     * the wet to nothing by the end of its block and back in over the next; mono's two outputs are one signal;
     * leaving it they differ again; nothing is ever non-finite. */
    using Engine = AlchemyLabAudio::AudioEngine;
    float inR[64];
    int   at = 1200 * 64;
    unsigned bad = 0, monoDiff = 0, stereoDiff = 0;
    auto run = [&](int blocks, unsigned* differ) {
        for (int b = 0; b < blocks; ++b, at += 64)
        {
            for (int i = 0; i < 64; ++i)
            {
                input[i] = 0.6f * std::sin((at + i) * 0.029f);
                inR[i]   = 0.5f * std::sin((at + i) * 0.041f);
            }
            engine.ProcessBlock(input, inR, left, right, 64);
            for (int i = 0; i < 64; ++i)
            {
                if (!std::isfinite(left[i]) || !std::isfinite(right[i])) ++bad;
                if (differ && left[i] != right[i]) ++*differ;
            }
        }
    };
    run(400, nullptr);
    engine.SetStereoMode(Engine::kStereoMidSide);
    run(1, nullptr);
    const bool fadedOut = left[63] == 0.0f && right[63] == 0.0f;
    run(1, nullptr);
    const bool fadedIn = std::fabs(left[0]) < 0.05f && std::fabs(right[0]) < 0.05f;
    run(400, nullptr);
    engine.SetStereoMode(Engine::kStereoMono);
    run(2, nullptr);            // (the side's share ramps out through a block)
    run(400, &monoDiff);
    engine.SetStereoMode(Engine::kStereoLocked);
    run(2, nullptr);
    run(400, &stereoDiff);
    std::printf("stereo modes: faded out %d, in %d; %u non-finite; mono differs %u, locked differs %u\n",
                fadedOut, fadedIn, bad, monoDiff, stereoDiff);
    if (!fadedOut || !fadedIn || bad || monoDiff || !stereoDiff) return 1;

    return mismatches || requests.load() == 0 ? 1 : 0;
}
