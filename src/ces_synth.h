// Real-time granular engine synthesiser. FMOD independent: the plugin and the offline renderer both use it.
//
// Per layer (engine, exhaust) it plays one-engine-cycle grains of the on-load and off-load sweeps, each grain
// stretched to the current firing period, neighbours overlapping only in a short raised-cosine crossfade.
// While the rpm moves the recording plays in order; while it holds, a small forward loop runs over the last
// grains, and the loop-back point is the grain whose start best matches the natural successor. Load drives
// the on-load / off-load crossfade. Near idle the idle recording takes over as a pitched seamless loop.
#pragma once
#include "ces_pack.h"
#include <memory>

namespace ces
{
constexpr float kMaxRpmRatio = 1.05f; // RPM Ratio ceiling: 1 = top of the recording, a little above it before the limiter

struct Params
{
    float rpmRatio = 0.1f;        // engine speed as a fraction of the redline: rpm / redline. 1 = top of the recording
    float idleRatio = 0.1f;       // rpmRatio at idle (idle rpm / redline); maps to the recording's idle
    float load = 0;               // 0 = closed throttle (off-load sweep), 1 = full load (on-load sweep)
    float volumeDb = 0;
    float balance = 0;            // -1 engine only .. 0 both .. +1 exhaust only
    float width = 0.2f;           // engine panned left, exhaust right by this much
    float blendStart = 0.08f;     // load where the off-load -> on-load crossfade starts
    float blendEnd = 0.25f;       // load where it ends
    float partialLevel = 0.6f;    // on-load level at blendEnd, relative to full load
    float fullLoadAt = 0.6f;      // load at and above which the on-load sweep plays at full level
    float offLoadDb = -6;         // off-load sweep level
    float loadSmoothMs = 150;
    float rpmSmoothMs = 30;
    float crossfade = 0.25f;      // grain crossfade, fraction of a grain
    int loopWindow = 2;           // grains; how far the player may drift before it skips or loops back
    float rpmLevelRangeDb = 10;   // level rises by this much from idle to the top of the sweeps
    float idleFadeStart = 0.02f;  // rpmRatio above idleRatio where the idle loop starts fading out
    float idleFadeWidth = 0.07f;  // rpmRatio range over which it fades out
    float idleLevelDb = 0;
    float pitchCents = 0;
    bool grainNormalize = true;   // per-grain level normalisation (off: the recording's own level changes)
    bool layerLock = false;       // engine and exhaust on one grain grid play the same grains (see Synth::SetPack); off:
                                  // each layer picks its own, as before the lock existed
    bool flow = false;            // while the rpm moves, keep to the recording's order: the next cycle, or the same cycle
                                  // again / a cycle skipped when the rpm moves slower / faster than the recording
                                  // (see Walker::Pick). Off: the walker as before the switch existed
};

class Synth
{
public:
    // Not real-time safe with respect to Process: the caller must not call both at once.
    void SetPack(std::shared_ptr<const Pack> pack);
    const Pack* GetPack() const { return pack_.get(); }
    void SetSampleRate(int rate) { outRate_ = rate > 0 ? rate : 48000; }
    void Reset();
    // Interleaved output, overwritten. Any channel count; channels beyond two stay silent.
    void Process(float* out, int frames, int channels, const Params& p);
    float CurrentRpmRatio() const { return smRpm_; }

private:
    static const int kChunk = 64, kMaxGrains = 24;
    struct Grain
    {
        const Sweep* s; long long start; long n; int F; double srcBase, ratio; float gain;
    };
    struct Walker
    {
        static constexpr int kMaxCand = 64, kTop = 5, kRecent = 4;
        int idx = -1;
        bool held = false;           // the target holds: grains are shuffled instead of played in order
        int recent_[kRecent] = { -1, -1, -1, -1 };
        int anchor = 0, adv = 0;     // held: the target grain last seen, and how many picks in a row it moved up
        uint32_t rng = 0x9E3779B9u;  // drives the shuffle
        int dir = 1, move = 0, still = 0, lastB = 0; // playing direction, the target's last move and grains since
        long off = 0;                // source offset of the current grain from its mark (phase alignment)
        float lastBf = -1, rate = 0; // flow: the target's position in the sweep (in grains) and how far it moves per grain played
        int Pick(const Sweep& s, float fr, int W, int pool, int cylinders, bool flow = false);
    };
    struct LayerState
    {
        Walker wa, wd;
        double nextAt = 0;
        Grain g[kMaxGrains]; int ng = 0;
        double idlePos = 0; float idleGain = 0;
        float duckGain = 1; // sweep level under the idle loop, ramped per chunk at render time
        void Clear() { wa = Walker(); wd = Walker(); nextAt = 0; ng = 0; idlePos = 0; idleGain = 0; duckGain = 1; }
    };
    void AddGrain(LayerState& L, const Sweep& s, int gi, long off, long long start, double dlen, int F, float gain);
    void RenderGrains(LayerState& L, long long c0, int len, float* dst);

    std::shared_ptr<const Pack> pack_;
    int outRate_ = 48000;
    long long clock_ = 0;
    bool primed_ = false;
    bool sharedGrid_ = false; // engine and exhaust on one grain grid: Params::layerLock can schedule both at once (see SetPack)
    float smRpm_ = 0, smLoad_ = 0, master_ = 0;
    LayerState ls_[2];
};
} // namespace ces
