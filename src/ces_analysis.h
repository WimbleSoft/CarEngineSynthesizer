// Offline analysis: turns recordings into an engine pack. Used by the cespack tool, not by the plugin.
#pragma once
#include "ces_pack.h"
#include <string>
#include <vector>
#include <utility>

namespace ces
{
static const int kAnalysisRate = 48000; // packs are always stored at this rate

// Reads a PCM (16/24/32-bit) or float WAV, mixes it to mono and resamples it to kAnalysisRate.
bool ReadWavMono(const std::string& path, std::vector<float>& out, std::string* error = nullptr);
bool WriteWavStereo16(const std::string& path, const std::vector<float>& left, const std::vector<float>& right, int rate);

// Normalised autocorrelation pitch estimate in [fmin, fmax] around sample c (0 when out of range).
float EstimatePitch(const std::vector<float>& x, size_t c, float fmin, float fmax, float* clarity, int window = 2048);

// Cuts a sweep into one-engine-cycle grains. rising = on-load sweep (pitch goes up over time).
bool AnalyseSweep(const std::vector<float>& x, bool rising, int cylinders, Sweep& out, std::string* log = nullptr);
// Engine and exhaust recordings of the same take: one shared grain grid (tracked on their mix).
bool AnalyseSweepPair(const std::vector<float>& engine, const std::vector<float>& exhaust, bool rising, int cylinders, Sweep& engineOut, Sweep& exhaustOut, std::string* log = nullptr);

// Firing frequency of an idle recording, the strong periodicity in [0.7, 1.3] x fLo closest to fLo.
float MeasureIdleFiring(const std::vector<float>& idle, float fLo);

// Level-normalised seamless loop (100 ms crossfade at the seam).
std::vector<int16_t> MakeIdleLoop(const std::vector<float>& idle);

struct PackSources
{
    std::vector<float> acc[2], dec[2], idle[2]; // [0] engine, [1] exhaust; exhaust may be empty
    // > 0: the sweeps are known to be linear in rpm over their whole length, on-load sweepLo -> sweepHi and
    // off-load sweepHi -> sweepLo (made or rendered sweeps). The grain grid then follows that line instead of
    // a pitch track, and the quiet ends are not cut.
    float sweepLoRpm = 0, sweepHiRpm = 0;
    // not empty: the sweeps' firing frequency measured elsewhere, as (seconds, Hz) points in the file's own time
    // (recordings whose speed curve the built-in tracker loses, e.g. clipped tops or very fast rises). The grain grid
    // then follows these curves instead of a pitch track, and the quiet ends are not cut.
    std::vector<std::pair<float, float>> accTrack, decTrack;
};
bool BuildPack(const PackSources& src, int cylinders, const std::string& name, Pack& out, std::string* log = nullptr);
} // namespace ces
