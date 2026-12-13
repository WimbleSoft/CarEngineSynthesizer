// cesrender: offline render through the synthesiser core (no FMOD), for listening and A/B checks.
//   cesrender <pack.ces> <out.wav> [scenario|fixed|hold|ab|drive=<file>] [solo=engine|exhaust] [param=value ...]
// scenario: the car's own timing: idle, up at full load following the on-load recording's speed curve and length,
//           2 s at the top, down off-load following the off-load recording's, idle.
// fixed:    24 s drive with the same timing for every pack (idle, 6 s full-load run to the top, 4 s off-load
//           coast, half-load, hold, coast).
// drive=<file>: a scripted drive, one "t rpmRatio load [pitchCents]" line per point (seconds), straight lines between.
// hold:     3 s each at idle and at RPM Ratio 0.25, 0.4, 0.6, 0.8 and 1.0, on-load, then the same off-load (36 s).
// ab:       the on-load recording, 1 s of silence, then the synthesiser driven by that recording's own
//           pitch curve at full load (left channel is what tools/abfft.py compares).
// Params: any ces::Params field by name, e.g. crossfade=0.3 loopWindow=8 blendEnd=0.4 offLoadDb=-3 idleRatio=0.12.
#include "../src/ces_analysis.h"
#include "../src/ces_synth.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#ifdef CES_TRACE
namespace ces { extern std::FILE* gTrace; }
#endif

static bool SetParam(ces::Params& p, const char* kv)
{
    const char* eq = std::strchr(kv, '=');
    if (!eq) return false;
    std::string k(kv, eq - kv); float v = (float)std::atof(eq + 1);
    struct { const char* n; float* f; } map[] = {
        { "rpmRatio", &p.rpmRatio }, { "idleRatio", &p.idleRatio }, { "load", &p.load }, { "volumeDb", &p.volumeDb }, { "balance", &p.balance }, { "width", &p.width },
        { "blendStart", &p.blendStart }, { "blendEnd", &p.blendEnd }, { "partialLevel", &p.partialLevel }, { "fullLoadAt", &p.fullLoadAt },
        { "offLoadDb", &p.offLoadDb }, { "loadSmoothMs", &p.loadSmoothMs }, { "rpmSmoothMs", &p.rpmSmoothMs }, { "crossfade", &p.crossfade },
        { "rpmLevelRangeDb", &p.rpmLevelRangeDb }, { "idleFadeStart", &p.idleFadeStart }, { "idleFadeWidth", &p.idleFadeWidth },
        { "idleLevelDb", &p.idleLevelDb }, { "pitchCents", &p.pitchCents } };
    for (auto& m : map) if (k == m.n) { *m.f = v; return true; }
    if (k == "loopWindow") { p.loopWindow = (int)v; return true; }
    if (k == "grainNormalize") { p.grainNormalize = v != 0; return true; }
    if (k == "layerLock") { p.layerLock = v != 0; return true; }
    if (k == "flow") { p.flow = v != 0; return true; }
    return false;
}

int main(int argc, char** argv)
{
    if (argc < 3) { std::printf("usage: cesrender <pack.ces> <out.wav> [scenario|fixed|hold|ab|drive=<file>] [solo=engine|exhaust] [param=value ...]\n"); return 2; }
    FILE* f = std::fopen(argv[1], "rb");
    if (!f) { std::printf("cannot open %s\n", argv[1]); return 1; }
    std::vector<uint8_t> bytes;
    { uint8_t b[65536]; size_t n; while ((n = std::fread(b, 1, sizeof b, f)) > 0) bytes.insert(bytes.end(), b, b + n); std::fclose(f); }
    auto pack = std::make_shared<ces::Pack>();
    std::string err;
    if (!ces::ReadPack(bytes.data(), bytes.size(), *pack, &err)) { std::printf("error: %s\n", err.c_str()); return 1; }
    const ces::Pack& P = *pack;
    std::printf("pack '%s': %u cyl, idle %.0f rpm, sweeps %.0f..%.0f rpm\n", P.name.c_str(), P.cylinders, P.IdleRpm(), P.FiringToRpm(P.fLo), P.FiringToRpm(P.fHi));

    const int SR = 48000, BLOCK = 64;
    bool ab = argc >= 4 && !std::strcmp(argv[3], "ab");
    std::vector<float> dT, dR, dL, dC; // drive script
    for (int i = 3; i < argc; ++i)
        if (!std::strncmp(argv[i], "drive=", 6))
        {
            FILE* df = std::fopen(argv[i] + 6, "r");
            if (!df) { std::printf("cannot open %s\n", argv[i] + 6); return 1; }
            float a, b, c;
            char ln[256];
            while (std::fgets(ln, sizeof ln, df))
            {
                float d = 0;
                if (std::sscanf(ln, "%f %f %f %f", &a, &b, &c, &d) >= 3) { dT.push_back(a); dR.push_back(b); dL.push_back(c); dC.push_back(d); }
            }
            std::fclose(df);
            if (dT.size() < 2) { std::printf("drive script needs two points or more\n"); return 1; }
        }
    const bool drive = !dT.empty();
    ces::Params prm;
    int solo = -1;
    if (ab)
    {
        // replay the on-load recording: full load, no level shaping, no idle loop, no smoothing
        prm.load = 1; prm.partialLevel = 1; prm.rpmLevelRangeDb = 0; prm.idleFadeStart = -100000; prm.idleFadeWidth = 1;
        prm.loadSmoothMs = 0; prm.rpmSmoothMs = 0; prm.grainNormalize = false;
    }
    for (int i = 3; i < argc; ++i)
    {
        if (!std::strcmp(argv[i], "ab") || !std::strcmp(argv[i], "scenario") || !std::strcmp(argv[i], "hold") || !std::strcmp(argv[i], "fixed")) continue;
        if (!std::strncmp(argv[i], "drive=", 6)) continue;
        if (!std::strncmp(argv[i], "solo=", 5)) { solo = !std::strcmp(argv[i] + 5, "exhaust") ? 1 : 0; continue; }
        if (!SetParam(prm, argv[i])) { std::printf("unknown argument %s\n", argv[i]); return 2; }
    }
    if (solo >= 0) { prm.balance = solo ? 1.0f : -1.0f; prm.width = 0; }
    else if (ab && pack->layer[1].Valid())
    {
        // keep the recordings' own engine/exhaust balance, so the A/B compares like with like
        float rel = pack->layer[0].acc.flatGain / pack->layer[1].acc.flatGain; // exhaust gain relative to engine
        prm.balance = rel < 1 ? rel - 1 : 1 - 1 / rel;
    }

#ifdef CES_TRACE
    if (const char* tp = std::getenv("CES_TRACE_FILE")) ces::gTrace = std::fopen(tp, "w");
#endif
    ces::Synth synth;
    synth.SetSampleRate(SR);
    synth.SetPack(pack);
    const ces::Sweep& A = P.layer[0].acc;
    const ces::Sweep& D = P.layer[0].dec;
    const bool fixed = argc >= 4 && !std::strcmp(argv[3], "fixed");
    // length of each recording's sweep, first to last grain mark
    const double Ta = (A.mark.back() - A.mark.front()) / (double)P.sampleRate, Td = (D.mark.back() - D.mark.front()) / (double)P.sampleRate;
    const double T = drive ? (double)dT.back() : ab ? (double)A.x.size() / P.sampleRate : argc >= 4 && !std::strcmp(argv[3], "hold") ? 36.0 : fixed ? 24.0 : 6.0 + Ta + Td;
    if (!ab) std::printf("on-load sweep %.1f s, off-load sweep %.1f s\n", Ta, Td);
    // scenario position u: 0.0 = idle, 1.0 = top of the recording, as an RPM Ratio
    const float idle = prm.idleRatio, top = 1.0f;
    auto toRatio = [&](float f) { return prm.idleRatio + (f - P.fIdle) / (P.fHi - P.fIdle) * (1 - prm.idleRatio); };
    const bool hold = argc >= 4 && !std::strcmp(argv[3], "hold");
    // firing frequency of a recording t seconds into its sweep, from its grain keys
    auto curve = [&](const ces::Sweep& S, double t)
    {
        double p = S.mark.front() + t * P.sampleRate;
        size_t j = (size_t)(std::upper_bound(S.mark.begin(), S.mark.end(), (uint32_t)std::min(p, 4e9)) - S.mark.begin());
        if (j > 0) --j;
        if (j + 1 >= S.mark.size()) j = S.mark.size() - 2;
        float u = (float)std::min(1.0, std::max(0.0, (p - S.mark[j]) / ((double)S.mark[j + 1] - S.mark[j])));
        return S.key[j] + (S.key[j + 1] - S.key[j]) * u;
    };
    auto scenario = [&](double t, float& rpm, float& load)
    {
        if (drive)
        {
            size_t j = 0;
            while (j + 2 < dT.size() && t >= dT[j + 1]) ++j;
            const double u = std::min(1.0, std::max(0.0, (t - dT[j]) / std::max(1e-6, (double)(dT[j + 1] - dT[j]))));
            rpm = dR[j] + (dR[j + 1] - dR[j]) * (float)u; load = dL[j] + (dL[j + 1] - dL[j]) * (float)u;
            prm.pitchCents = dC[j] + (dC[j + 1] - dC[j]) * (float)u;
            return;
        }
        if (!hold && !fixed)
        {
            // the car's own timing: 2 s idle, up at full load the way and as long as the on-load recording goes,
            // 2 s at the top, down off-load the way and as long as the off-load recording goes, 2 s idle
            if (t < 2) { rpm = idle; load = 0.05f; }
            else if (t < 2 + Ta) { rpm = toRatio(curve(A, t - 2)); load = 1; }
            else if (t < 4 + Ta) { rpm = toRatio(A.key.back()); load = 1; }
            else if (t < 4 + Ta + Td) { rpm = toRatio(curve(D, t - 4 - Ta)); load = 0; }
            else { rpm = idle; load = 0.05f; }
            return;
        }
        if (hold)
        {
            // held RPM: 3 s each at idle, 0.25, 0.4, 0.6, 0.8, 1.0, at full load, then the same off-load
            const float steps[] = { idle, 0.25f, 0.4f, 0.6f, 0.8f, 1.0f };
            int k = (int)(t / 3); load = k < 6 ? 1.0f : 0.0f; rpm = steps[k % 6];
            return;
        }
        auto at = [&](float u) { return idle + u * (top - idle); };
        auto lerp = [](float a, float b, double u) { return a + (b - a) * (float)u; };
        if (t < 2) { rpm = at(0); load = 0.05f; }
        else if (t < 8) { rpm = lerp(at(0), at(1), (t - 2) / 6); load = 1; }
        else if (t < 12) { rpm = lerp(at(1), at(0.02f), (t - 8) / 4); load = 0; }
        else if (t < 14) { rpm = at(0.01f); load = 0.05f; }
        else if (t < 17) { rpm = lerp(at(0.01f), at(0.62f), (t - 14) / 3); load = 0.5f; }
        else if (t < 20) { rpm = at(0.62f); load = 1; }
        else { rpm = lerp(at(0.62f), at(0), (t - 20) / 3); load = 0; }
    };
    // ab: firing frequency of the on-load recording at time t, from its grain keys
    auto replay = [&](double t)
    {
        double p = t * P.sampleRate;
        size_t j = (size_t)(std::upper_bound(A.mark.begin(), A.mark.end(), (uint32_t)std::min(p, 4e9)) - A.mark.begin());
        if (j > 0) --j;
        if (j + 1 >= A.mark.size()) j = A.mark.size() - 2;
        float u = (float)std::min(1.0, std::max(0.0, (p - A.mark[j]) / ((double)A.mark[j + 1] - A.mark[j])));
        return A.key[j] + (A.key[j + 1] - A.key[j]) * u;
    };

    const size_t total = (size_t)(T * SR);
    std::vector<float> L(total), R(total), blk(BLOCK * 2);
    for (size_t at = 0; at < total; at += BLOCK)
    {
        double t = (double)at / SR;
        if (ab)
        {
            // grains are committed up to half a crossfade ahead of the block, so read the curve there
            // (the prototype read it at each grain's own start)
            float f0 = replay(t);
            prm.rpmRatio = toRatio(replay(t + (0.5 * prm.crossfade * P.cylinders / f0) + BLOCK * 0.5 / SR));
        }
        else scenario(t, prm.rpmRatio, prm.load);
        int n = (int)std::min<size_t>(BLOCK, total - at);
        synth.Process(blk.data(), n, 2, prm);
        for (int k = 0; k < n; ++k) { L[at + k] = blk[2 * k]; R[at + k] = blk[2 * k + 1]; }
    }
#ifdef CES_TRACE
    if (ces::gTrace) std::fclose(ces::gTrace);
#endif
    float pk = 0;
    for (size_t k = 0; k < total; ++k) pk = std::max(pk, std::max(std::fabs(L[k]), std::fabs(R[k])));
    std::printf("synth peak %.3f (%.1f dBFS) at Volume 0 dB\n", pk, 20 * std::log10(pk + 1e-9f));
    if (ab)
    {
        // original: same per-sweep gain and panning as the synth uses
        const ces::Sweep& X = P.layer[1].acc;
        const float w = prm.width, gl = 0.5f * (1 + w), gr = 0.5f * (1 - w);
        const float lgE = std::min(1.0f, 1 - prm.balance), lgX = std::min(1.0f, 1 + prm.balance);
        size_t n0 = A.x.size() * SR / P.sampleRate, gap = SR;
        std::vector<float> oL(n0 + gap, 0), oR(n0 + gap, 0);
        for (size_t k = 0; k < n0; ++k)
        {
            float e = A.At((long)k) * A.flatGain * lgE, h = k < X.x.size() ? X.At((long)k) * X.flatGain * lgX : 0;
            oL[k] = gl * e + gr * h; oR[k] = gr * e + gl * h;
            pk = std::max(pk, std::max(std::fabs(oL[k]), std::fabs(oR[k])));
        }
        L.insert(L.begin(), oL.begin(), oL.end()); R.insert(R.begin(), oR.begin(), oR.end());
        std::printf("A/B: original %zu samples, then 1 s gap, then synth\n", n0);
    }
    float g = 0.707f / (pk + 1e-9f);
    for (size_t k = 0; k < L.size(); ++k) { L[k] *= g; R[k] *= g; }
    if (!ces::WriteWavStereo16(argv[2], L, R, SR)) { std::printf("cannot write %s\n", argv[2]); return 1; }
    std::printf("wrote %s (normalised by %.2f)\n", argv[2], g);
    return 0;
}
