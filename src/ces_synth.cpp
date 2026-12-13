#include "ces_synth.h"
#include <algorithm>
#include <cmath>
#include <cstring>
#ifdef CES_TRACE
#include <cstdio>
#endif

namespace ces
{
#ifdef CES_TRACE
std::FILE* gTrace = nullptr; // offline tools only (cesrender built with /DCES_TRACE): one line per scheduled grain
#endif
static const float kPi = 3.14159265f;
static const float kMinLoopSec = 0.2f; // shuffle pool half-width, in seconds of grains
static const int kMinPool = 6;          // and in grains
static float DbToGain(float db) { return db <= -80.0f ? 0.0f : std::pow(10.0f, db / 20.0f); }
static float Clamp01(float v) { return v < 0 ? 0 : v > 1 ? 1 : v; }

// Gain of one grain. Normalising evens out the level along a sweep, but only by kMaxNormGain either way: the
// quiet ends of a recording (a fading idle, a lead-in) are mostly noise and rumble, and raising them to the
// level of the rest makes them hiss.
static const int kNearPool = 3;         // grains either side of the target that the shuffle always may use
static const float kPoolSpread = 0.04f; // further grains only if recorded within 4 % of the target grain's speed
static const int kMinCand = 10;          // ... widened, up to kMaxPoolSpread, until this many grains qualify
static const float kMaxPoolSpread = 0.2f;
static const float kMaxNormGain = 2.0f;  // 6 dB
// A quiet off-load sweep is raised by at most this much more than the on-load sweep.
static const float kMaxSweepGain = 4.0f; // 12 dB
static float GrainGain(const Sweep& s, int i, bool normalize, float trim)
{
    if (!normalize) return s.flatGain * trim;
    return std::max(s.flatGain / kMaxNormGain, std::min(s.flatGain * kMaxNormGain, s.gain[i])) * trim;
}

void Synth::SetPack(std::shared_ptr<const Pack> pack)
{
    pack_ = std::move(pack);
    // engine and exhaust cut on one grain grid (cespack does this for a pair of one take): with Params::layerLock both
    // layers play the same grains with the same phase shifts, picked on the engine layer, so they stay as locked to
    // each other as they were recorded. Picked per layer, each layer's own phase search slid the two apart by up to a
    // firing period and they cancelled (FordVan: down to -13 dB under their power sum at full throttle). Off by
    // default: the cars tuned before the lock keep their sound
    sharedGrid_ = false;
    if (pack_)
    {
        const Layer &E = pack_->layer[0], &X = pack_->layer[1];
        sharedGrid_ = E.Valid() && X.Valid() && E.acc.mark == X.acc.mark && E.dec.mark == X.dec.mark;
    }
    Reset();
}

void Synth::Reset()
{
    clock_ = 0;
    primed_ = false;
    for (LayerState& L : ls_) L.Clear();
}

// Picks the next grain of a sweep for firing frequency fr.
// Moving target: follows it along the recording grain by grain, forwards or backwards (a rising speed on the
// off-load sweep runs against the recording); drift of more than W grains is corrected by skipping, more than
// 2W+1 by a jump.
// Held target (it stands still behind the playback, or the sweep has ended): every grain is drawn at random from the
// grains within W of the target, among the few whose start looks most like the natural successor of the grain
// just played, and never one of the last few played. Engine cycles of one speed are alike, so the shuffle
// sounds like a steady engine without the period of a loop.
static double StartMatch(const Sweep& s, int j, long shift, long ref, int step = 2)
{
    long L = (long)(s.mark[j + 1] - s.mark[j]) / 3; double num = 0, e1 = 0, e2 = 0;
    for (long k = -L / 2; k < L; k += step)
    {
        long a = (long)s.mark[j] + shift + k, c = ref + k;
        if (a < 0 || c < 0 || a >= (long)s.x.size() || c >= (long)s.x.size()) continue;
        float xa = s.At(a), xc = s.At(c);
        num += xa * xc; e1 += xa * xa; e2 += xc * xc;
    }
    return num / (std::sqrt(e1 * e2) + 1e-12);
}

// Flow (Params::flow): while the target moves at least kFlowMinRate grains of the sweep per grain played, the walker
// keeps to the recording's own order. The next grain is the natural successor while the target is within kFlowTol
// grains of it; when the rpm moves faster than the recording the walker skips just enough cycles, when slower it plays
// a cycle again (or steps back), so a run at half the recording's speed plays every cycle twice and one at twice its
// speed every other cycle, instead of shuffling or catching up in bursts. Cycles of one take a grain or two apart are
// nearly alike, so these joins keep the firing rhythm and the timbre's steady progress; the phase search below aligns
// them like any other. A target that stands (or creeps) falls back to the shuffle.
static const float kFlowMinRate = 0.3f; // grains per grain played
static const float kFlowTol = 0.75f;     // grains
static const float kFlowJump = 24.0f;   // grains: further off than this, jump straight to the target

int Synth::Walker::Pick(const Sweep& s, float fr, int W, int pool, int cylinders, bool flow)
{
    const int N = (int)s.key.size(), last = N - 2; // last playable grain (grain i needs mark i+1)
    int b = 0; float bd = 1e30f;
    for (int i = 0; i < N; ++i) { float d = std::fabs(s.key[i] - fr); if (d < bd) { bd = d; b = i; } }
    b = std::min(b, last);
    if (idx > last) idx = last;
    if (idx < 0) { idx = b; held = false; off = 0; dir = 1; lastB = b; still = 0; }
    else
    {
        // which way the target moves along the sweep, and for how many grains it has not moved
        const int db = b - lastB; lastB = b;
        if (db != 0) { move = db > 0 ? 1 : -1; still = 0; } else if (still < 1000) ++still;
        const int prev = idx;
        const long ref = (long)s.mark[std::min(last, idx + 1)] + off; // where playback would continue by itself
        bool shuffle = false, flowed = false;
        if (flow)
        {
            // the target's fractional position between the grain nearest to it and the neighbour on its side
            float bf = (float)b;
            const int n2 = (b + 1 < N && (s.key[b + 1] - s.key[b]) * (fr - s.key[b]) > 0) ? b + 1 : b - 1;
            if (n2 >= 0 && n2 < N && s.key[n2] != s.key[b]) bf = b + (n2 - b) * Clamp01((fr - s.key[b]) / (s.key[n2] - s.key[b]));
            bf = std::min(bf, (float)last);
            rate += ((lastBf < 0 ? 0.0f : bf - lastBf) - rate) * 0.3f;
            lastBf = bf;
            if (std::fabs(rate) >= kFlowMinRate)
            {
                const float e = bf - (idx + 1); // how far the target is from the natural successor
                int next = idx + 1;
                if (std::fabs(e) > kFlowJump) next = (int)std::lround(bf);
                else if (e > kFlowTol) next = idx + 1 + (int)std::ceil(e - kFlowTol);    // faster: skip
                else if (e < -kFlowTol) next = idx + 1 + (int)std::floor(e + kFlowTol); // slower: again / back
                idx = std::max(0, std::min(last, next));
                held = false; adv = 0; dir = rate < 0 ? -1 : 1; anchor = b;
                flowed = true;
            }
        }
        if (flowed) {}
        else if (held)
        {
            // the shuffle goes on while the target stays or drifts; a target that keeps moving one way
            // (three grains in a row) or leaves the pool goes back to following the recording
            adv = db > 0 ? std::max(adv, 0) + 1 : db < 0 ? std::min(adv, 0) - 1 : 0;
            if (adv >= 3 || adv <= -3 || std::abs(b - anchor) > pool) { held = false; dir = adv < 0 ? -1 : 1; adv = 0; idx = b; }
            else { anchor = b; shuffle = true; }
        }
        else
        {
            // follow the target grain by grain, in whichever direction it moves: d is how far the target is
            // ahead of the next grain in the playing direction
            int d = dir > 0 ? b - (idx + 1) : (idx - 1) - b;
            if (d < -2 && move == -dir && still <= 1) { dir = -dir; d = dir > 0 ? b - (idx + 1) : (idx - 1) - b; } // the target turned round
            int next = idx;
            if (d > 2 * W + 1 || d < -3 * W) next = b;      // far off: jump
            else if (d > W) next = idx + 2 * dir;            // behind: catch up by skipping
            else if (d >= -2) next = idx + dir;              // with the target, or a grain or two past it
            else shuffle = true;                             // the target stands still behind us
            if (!shuffle && (next < 0 || next > last)) shuffle = true; // the end of the sweep
            if (shuffle) { held = true; anchor = b; adv = 0; } else idx = next;
        }
        if (shuffle)
        {
            // rank the grains of the pool, 'pool' either side of the target (shifted inwards at the ends of
            // the sweep so that it stays as large), by how well their start matches the natural successor
            int lo = b - pool, hi = b + pool;
            if (lo < 0) { hi -= lo; lo = 0; }
            if (hi > last) { lo -= hi - last; hi = last; }
            lo = std::max(0, lo);
            // where the recording sweeps fast, grains a few places apart differ in speed and so in timbre:
            // beyond the nearest few, keep to grains recorded within kPoolSpread of the target grain's speed.
            // Too few grains make an audible loop, so the spread is widened until kMinCand qualify
            // (the ends of a sweep, where an idle has to come out of a few cycles)
            float spread = kPoolSpread; int have = 0;
            for (;;)
            {
                have = 0;
                for (int j = lo; j <= hi; ++j) have += std::abs(j - b) <= kNearPool || std::fabs(s.key[j] / s.key[b] - 1.0f) <= spread;
                if (have >= kMinCand || spread >= kMaxPoolSpread) break;
                spread = std::min(kMaxPoolSpread, spread * 1.5f);
            }
            const int nRecent = std::min((int)kRecent, have / 2); // few grains: allow repeats sooner, not a fixed order
            int cand[kMaxCand]; double ccs[kMaxCand]; int nc = 0;
            for (int j = lo; j <= hi && nc < kMaxCand; ++j)
            {
                bool recent = false;
                for (int r = 0; r < nRecent; ++r) recent |= recent_[r] == j;
                if (recent) continue;
                if (std::abs(j - b) > kNearPool && std::fabs(s.key[j] / s.key[b] - 1.0f) > spread) continue;
                double cc = StartMatch(s, j, 0, ref);
                int k = nc++;
                while (k > 0 && ccs[k - 1] < cc) { cand[k] = cand[k - 1]; ccs[k] = ccs[k - 1]; --k; }
                cand[k] = j; ccs[k] = cc;
            }
            if (nc > 0)
            {
                rng = rng * 1664525u + 1013904223u;
                idx = cand[(rng >> 8) % (uint32_t)std::min(nc, kTop)];
            }
            else idx = b;
        }
        idx = std::max(0, std::min(last, idx));
        if (idx != prev + 1)
        {
            // not the natural successor (a skip, a jump, a step back or a shuffled grain). The grain grid is
            // not locked to the firing phase, so slide the grain by up to half a firing period to where it
            // lines up with the natural successor: the crossfade then joins like with like instead of cancelling
            const long half = (long)(s.mark[idx + 1] - s.mark[idx]) / (2 * std::max(1, cylinders));
            // flow: search around the offset playing now, not around the mark. The firing drifts against the grain grid
            // along a take; centred on the mark the search wraps a whole firing period once the drift reaches half of
            // one, and the rhythm stumbles there. A quarter grain off the mark it starts again from the mark
            const long centre = flowed && std::labs(off) <= (long)(s.mark[idx + 1] - s.mark[idx]) / 4 ? off : 0;
            long bestShift = centre; double bc = -1e30;
            for (long sh = centre - half; sh <= centre + half; sh += 4) // coarse search, then refine around the best
            {
                double cc = StartMatch(s, idx, sh, ref, 6);
                if (cc > bc) { bc = cc; bestShift = sh; }
            }
            const long mid = bestShift;
            for (long sh = mid - 3; sh <= mid + 3; ++sh)
            {
                double cc = StartMatch(s, idx, sh, ref, 6);
                if (cc > bc) { bc = cc; bestShift = sh; }
            }
            off = bestShift;
        }
    }
    idx = std::max(0, std::min(last, idx));
    for (int r = kRecent - 1; r > 0; --r) recent_[r] = recent_[r - 1];
    recent_[0] = idx;
    return idx;
}

void Synth::AddGrain(LayerState& L, const Sweep& s, int gi, long off, long long start, double dlen, int F, float gain)
{
    if (L.ng >= kMaxGrains) return;
    double srcLen = (double)s.mark[gi + 1] - (double)s.mark[gi];
    Grain& g = L.g[L.ng++];
    g.s = &s; g.start = start; g.n = (long)dlen + F; g.F = F; g.gain = gain;
    // source samples per output sample: the grain's srcLen source samples are spread over dlen output samples
    g.ratio = srcLen / dlen;
    g.srcBase = (double)s.mark[gi] + off - (F / 2) * g.ratio;
}

void Synth::RenderGrains(LayerState& L, long long c0, int len, float* dst)
{
    for (int gi = 0; gi < L.ng;)
    {
        Grain& g = L.g[gi];
        const Sweep& s = *g.s;
        const long size = (long)s.x.size();
        long kFrom = (long)std::max<long long>(0, c0 - g.start), kTo = (long)std::min<long long>(g.n, c0 + len - g.start);
        for (long k = kFrom; k < kTo; ++k)
        {
            float w = 1;
            if (k < g.F) w = 0.5f - 0.5f * std::cos(kPi * k / g.F);
            else if (k > g.n - g.F) w = 0.5f - 0.5f * std::cos(kPi * (g.n - k) / g.F);
            double sp = g.srcBase + k * g.ratio;
            long i0 = (long)std::floor(sp); float fr = (float)(sp - i0);
            if (i0 < 1 || i0 + 2 >= size) continue;
            // 4-point Catmull-Rom interpolation
            float xm = s.At(i0 - 1), x0 = s.At(i0), x1 = s.At(i0 + 1), x2 = s.At(i0 + 2);
            float a1 = 0.5f * (x1 - xm), a2 = xm - 2.5f * x0 + 2 * x1 - 0.5f * x2, a3 = 0.5f * (x2 - xm) + 1.5f * (x0 - x1);
            dst[g.start + k - c0] += g.gain * w * (((a3 * fr + a2) * fr + a1) * fr + x0);
        }
        if (g.start + g.n <= c0 + len) L.g[gi] = L.g[--L.ng]; // finished
        else ++gi;
    }
}

void Synth::Process(float* out, int frames, int channels, const Params& p)
{
    std::memset(out, 0, sizeof(float) * (size_t)frames * (size_t)channels);
    const Pack* pk = pack_.get();
    if (!pk || frames <= 0 || channels <= 0) { clock_ += frames > 0 ? frames : 0; return; }
    const double outSR = outRate_, packSR = pk->sampleRate;
    const float pitch = std::pow(2.0f, p.pitchCents / 1200.0f);
    // rpmRatio idleRatio..1 spans the recording's idle..top firing frequency, linearly; it is held at kMaxRpmRatio
    // (just past the top, before the limiter) and continues below idle
    const float idleR = std::max(0.0f, std::min(0.95f, p.idleRatio)), span = 1 - idleR;
    const int W = std::max(1, p.loopWindow);
    const float xf = std::max(0.02f, std::min(0.5f, p.crossfade));
    const float bal = std::max(-1.0f, std::min(1.0f, p.balance)), width = Clamp01(p.width);
    const float layerGain[2] = { std::min(1.0f, 1 - bal), std::min(1.0f, 1 + bal) };
    const float panL[2] = { 0.5f * (1 + width), 0.5f * (1 - width) };
    const float target = std::min(kMaxRpmRatio, p.rpmRatio);
    const bool lock = sharedGrid_ && p.layerLock;
    if (!primed_) { smRpm_ = target; smLoad_ = p.load; master_ = DbToGain(p.volumeDb); primed_ = true; }

    float buf[2][kChunk];
    for (int c0 = 0; c0 < frames; c0 += kChunk)
    {
        const int len = std::min(kChunk, frames - c0);
        const double dt = len / outSR;
        smRpm_ += (target - smRpm_) * (p.rpmSmoothMs > 0 ? (float)(1.0 - std::exp(-dt / (p.rpmSmoothMs * 0.001))) : 1.0f);
        smLoad_ += (p.load - smLoad_) * (p.loadSmoothMs > 0 ? (float)(1.0 - std::exp(-dt / (p.loadSmoothMs * 0.001))) : 1.0f);
        const float ratio = smRpm_, load = Clamp01(smLoad_);
        const float fr = std::max(1.0f, (pk->fIdle + (ratio - idleR) / span * (pk->fHi - pk->fIdle)) * pitch);
        // level: rises over the sweep range; idle loop takes over near idle
        const float u = Clamp01((fr - pk->fIdle) / std::max(1e-3f, pk->fHi - pk->fIdle));
        const float lvl = DbToGain(-p.rpmLevelRangeDb * (1 - u));
        // idle loop <-> sweeps: equal-power crossfade (the two are uncorrelated; a linear one dips 3 dB half way)
        const float fIdle = Clamp01((ratio - idleR - p.idleFadeStart) / std::max(1e-3f, p.idleFadeWidth));
        const float gIdle = std::cos(0.5f * kPi * fIdle), gSweep = std::sin(0.5f * kPi * fIdle);
        // load: one sweep in steady state (two sweeps at once comb-filter), equal-power crossfade in between
        const float x = Clamp01((load - p.blendStart) / std::max(1e-3f, p.blendEnd - p.blendStart));
        const float part = p.partialLevel + (1 - p.partialLevel) * Clamp01(load / std::max(1e-3f, p.fullLoadAt));
        const float gOn0 = std::sin(x * 0.5f * kPi) * lvl * part;
        const float gOff0 = std::cos(x * 0.5f * kPi) * lvl * DbToGain(p.offLoadDb);
        const long long t0 = clock_ + c0, t1 = t0 + len;
        const double est = pk->cylinders * outSR / fr; // nominal grain length in output samples
// a held RPM shuffles grains from at least kMinLoopSec, and at least kMinPool grains, either side of the
        // target: a pool of a few grains is heard as a loop, at low RPM (long grains) as much as at high RPM
        const int pool = std::max(std::max(W, kMinPool), (int)std::ceil(kMinLoopSec * fr / pk->cylinders));

        // grain scheduling: picks on 'lead' (its walkers and clock), grains added to layers l0..l1 that play
        auto Schedule = [&](LayerState& S, const Layer& Lead, int l0, int l1, bool ducked)
        {
            const float gOn = gOn0, gOff = gOff0;
            if (S.nextAt < (double)t0 - 4 * est) S.nextAt = (double)t0; // fell behind (e.g. after a pause)
            // fully ducked under the idle loop: schedule nothing ahead, so the first grain starts in the chunk
            // where the sweep becomes audible
            if (ducked) S.nextAt = std::max(S.nextAt, (double)t1);
            else if (gOn <= 1e-4f && gOff <= 1e-4f) S.nextAt = std::max(S.nextAt, (double)t1);
            else for (int guard = 0; guard < 16; ++guard)
            {
                if (S.nextAt - 0.75 * xf * est - 2 >= (double)t1) break; // cheap check before picking
                Walker wa = S.wa, wd = S.wd;
                const int ga = wa.Pick(Lead.acc, fr, W, pool, (int)pk->cylinders, p.flow), gd = wd.Pick(Lead.dec, fr, W, pool, (int)pk->cylinders, p.flow);
                double dlen = ((double)Lead.acc.mark[ga + 1] - (double)Lead.acc.mark[ga]) * Lead.acc.key[ga] / fr * outSR / packSR;
                if (dlen < 16) dlen = est;
                const int F = std::max(8, (int)(xf * dlen));
                const long long start = (long long)S.nextAt - F / 2;
                if (start >= t1) break;
                S.wa = wa; S.wd = wd;
#ifdef CES_TRACE
                if (gTrace) std::fprintf(gTrace, "%lld %d %ld %d %d %d %ld %d %d %.4f %.4f %.4f %.2f %.4f %.4f\n", start, ga, wa.off, (int)wa.held, wa.lastB,
                                         gd, wd.off, (int)wd.held, wd.lastB, fr, Lead.acc.key[ga], Lead.dec.key[gd], dlen, gOn, gOff);
#endif
                for (int li = l0; li <= l1; ++li)
                {
                    const Layer& Ly = pk->layer[li];
                    if (!Ly.Valid() || layerGain[li] <= 0) continue;
                    // an off-load sweep recorded much quieter than the on-load one is not raised all the way to it
                    const float decTrim = std::min(1.0f, kMaxSweepGain * Ly.acc.flatGain / Ly.dec.flatGain);
                    if (gOn > 1e-4f) AddGrain(ls_[li], Ly.acc, ga, wa.off, start, dlen, F, gOn * GrainGain(Ly.acc, ga, p.grainNormalize, 1.0f));
                    if (gOff > 1e-4f) AddGrain(ls_[li], Ly.dec, gd, wd.off, start, dlen, F, gOff * GrainGain(Ly.dec, gd, p.grainNormalize, decTrim));
                }
                S.nextAt += dlen;
            }
        };
        if (lock)
        {
            // one schedule for both layers, on the engine layer even when only the exhaust plays (two instances,
            // one per layer, then pick the same grains); ducked when every playing layer is
            bool ducked = true;
            for (int li = 0; li < 2; ++li)
            {
                const Layer& Ly = pk->layer[li];
                if (!Ly.Valid() || layerGain[li] <= 0) continue;
                const float duck = Ly.idle.empty() ? 1.0f : gSweep;
                ducked = ducked && duck <= 1e-4f && ls_[li].duckGain <= 1e-4f;
            }
            Schedule(ls_[0], pk->layer[0], 0, 1, ducked);
        }

        for (int li = 0; li < 2; ++li)
        {
            float* dst = buf[li];
            std::memset(dst, 0, sizeof(float) * len);
            const Layer& Ly = pk->layer[li];
            LayerState& L = ls_[li];
            if (!Ly.Valid() || layerGain[li] <= 0) { L.ng = 0; continue; }
            // the sweeps give way to the idle loop near idle (only when the layer has one)
            // the duck is applied to the rendered grains, ramped per chunk, not baked into each grain: a grain is a
            // whole engine cycle long (150 ms at a V8's idle), so a grain started while the idle loop still covered
            // the sweep would hold the sweep near silence that long after the idle loop let go
            const float duck = Ly.idle.empty() ? 1.0f : gSweep;
            if (!lock) Schedule(L, Ly, li, li, duck <= 1e-4f && L.duckGain <= 1e-4f);
            RenderGrains(L, t0, len, dst);
            {
                float d = L.duckGain; const float dd = (duck - d) / len;
                if (d != 1.0f || duck != 1.0f) for (int k = 0; k < len; ++k) { d += dd; dst[k] *= d; }
                L.duckGain = duck;
            }
            // idle loop, pitched to the current firing frequency, gain ramped across the chunk
            if (!Ly.idle.empty())
            {
                const float target = gIdle * lvl * DbToGain(p.idleLevelDb);
                const double rate = fr / pk->fIdle * packSR / outSR;
                const size_t N = Ly.idle.size();
                float g = L.idleGain; const float dg = (target - g) / len;
                if (target > 1e-5f || g > 1e-5f)
                    for (int k = 0; k < len; ++k)
                    {
                        g += dg;
                        size_t i0 = (size_t)L.idlePos; float f = (float)(L.idlePos - i0);
                        float v = Ly.idle[i0 % N] * (1 - f) + Ly.idle[(i0 + 1) % N] * f;
                        dst[k] += g * v * (1.0f / 32768.0f);
                        L.idlePos += rate; if (L.idlePos >= N) L.idlePos -= N;
                    }
                else { L.idlePos += rate * len; L.idlePos = std::fmod(L.idlePos, (double)N); }
                L.idleGain = target;
            }
        }
        // mix: engine left of centre, exhaust right, master volume ramped
        const float mTarget = DbToGain(p.volumeDb), dm = (mTarget - master_) / len;
        float m = master_;
        for (int k = 0; k < len; ++k)
        {
            m += dm;
            const float e = buf[0][k] * layerGain[0] * m, h = buf[1][k] * layerGain[1] * m;
            float* o = out + (size_t)(c0 + k) * channels;
            if (channels == 1) o[0] = 0.5f * (e + h);
            else { o[0] = panL[0] * e + panL[1] * h; o[1] = (1 - panL[0]) * e + (1 - panL[1]) * h; }
        }
        master_ = mTarget;
    }
    clock_ += frames;
}
} // namespace ces
