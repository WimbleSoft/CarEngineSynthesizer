#include "ces_analysis.h"
#include <algorithm>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstring>

namespace ces
{
static const int SR = kAnalysisRate;

static void Log(std::string* log, const char* fmt, ...)
{
    if (!log) return;
    char buf[512];
    va_list ap; va_start(ap, fmt); std::vsnprintf(buf, sizeof buf, fmt, ap); va_end(ap);
    *log += buf;
}

bool ReadWavMono(const std::string& path, std::vector<float>& out, std::string* error)
{
    FILE* f = std::fopen(path.c_str(), "rb");
    if (!f) { if (error) *error = "cannot open " + path; return false; }
    std::vector<unsigned char> b;
    unsigned char buf[65536]; size_t n;
    while ((n = std::fread(buf, 1, sizeof buf, f)) > 0) b.insert(b.end(), buf, buf + n);
    std::fclose(f);
    if (b.size() < 12 || std::memcmp(&b[0], "RIFF", 4) || std::memcmp(&b[8], "WAVE", 4)) { if (error) *error = path + " is not a WAV file"; return false; }
    auto u16 = [&](size_t i) { return (unsigned)(b[i] | (b[i + 1] << 8)); };
    auto u32 = [&](size_t i) { return (unsigned)(b[i] | (b[i + 1] << 8) | (b[i + 2] << 16) | ((unsigned)b[i + 3] << 24)); };
    size_t i = 12; unsigned fmt = 1, ch = 1, bits = 16, rate = SR; bool haveFmt = false;
    while (i + 8 <= b.size())
    {
        unsigned sz = u32(i + 4);
        if (!std::memcmp(&b[i], "fmt ", 4) && i + 24 <= b.size())
        {
            fmt = u16(i + 8); ch = u16(i + 10); rate = u32(i + 12); bits = u16(i + 22); haveFmt = true;
            if (fmt == 0xFFFE && i + 34 <= b.size()) fmt = u16(i + 32); // WAVE_FORMAT_EXTENSIBLE: sub-format tag
        }
        if (!std::memcmp(&b[i], "data", 4) && haveFmt)
        {
            if (!((fmt == 1 && (bits == 16 || bits == 24 || bits == 32)) || (fmt == 3 && bits == 32)) || ch < 1 || rate < 8000)
            { if (error) *error = path + ": only 16/24/32-bit PCM or 32-bit float WAV"; return false; }
            size_t bps = bits / 8, avail = std::min<size_t>(sz, b.size() - (i + 8));
            size_t frames = avail / (ch * bps);
            std::vector<float> m(frames, 0.0f);
            const unsigned char* d = &b[i + 8];
            for (size_t k = 0; k < frames; ++k)
            {
                float acc = 0;
                for (unsigned c = 0; c < ch; ++c)
                {
                    const unsigned char* p = d + (k * ch + c) * bps;
                    float v;
                    if (fmt == 3) std::memcpy(&v, p, 4);
                    else if (bits == 16) v = (short)(p[0] | (p[1] << 8)) / 32768.0f;
                    else if (bits == 24) v = (float)(((int)((p[0] << 8) | (p[1] << 16) | ((unsigned)p[2] << 24))) >> 8) / 8388608.0f;
                    else v = (float)((int)(p[0] | (p[1] << 8) | (p[2] << 16) | ((unsigned)p[3] << 24))) / 2147483648.0f;
                    acc += v;
                }
                m[k] = acc / (float)ch;
            }
            if (rate != (unsigned)SR && frames > 1) // linear resample to the analysis rate
            {
                std::vector<float> r((size_t)((double)frames * SR / rate));
                for (size_t k = 0; k < r.size(); ++k)
                {
                    double sp = (double)k * rate / SR; size_t i0 = (size_t)sp; float fr = (float)(sp - i0);
                    r[k] = i0 + 1 < m.size() ? m[i0] * (1 - fr) + m[i0 + 1] * fr : m.back();
                }
                m.swap(r);
            }
            out.swap(m);
            return true;
        }
        i += 8 + sz + (sz & 1);
    }
    if (error) *error = path + ": no data chunk";
    return false;
}

bool WriteWavStereo16(const std::string& path, const std::vector<float>& l, const std::vector<float>& r, int rate)
{
    FILE* f = std::fopen(path.c_str(), "wb");
    if (!f) return false;
    unsigned n = (unsigned)std::min(l.size(), r.size()), data = n * 4;
    auto w32 = [&](unsigned v) { std::fwrite(&v, 4, 1, f); };
    auto w16 = [&](unsigned short v) { std::fwrite(&v, 2, 1, f); };
    std::fwrite("RIFF", 1, 4, f); w32(36 + data); std::fwrite("WAVEfmt ", 1, 8, f);
    w32(16); w16(1); w16(2); w32(rate); w32(rate * 4); w16(4); w16(16);
    std::fwrite("data", 1, 4, f); w32(data);
    for (unsigned k = 0; k < n; ++k)
    {
        short a = (short)std::max(-32767.0f, std::min(32767.0f, l[k] * 32767));
        short c = (short)std::max(-32767.0f, std::min(32767.0f, r[k] * 32767));
        std::fwrite(&a, 2, 1, f); std::fwrite(&c, 2, 1, f);
    }
    std::fclose(f);
    return true;
}

float EstimatePitch(const std::vector<float>& x, size_t c, float fmin, float fmax, float* clarity, int window)
{
    const int W = window;
    int lagMin = std::max(2, (int)(SR / fmax)), lagMax = (int)(SR / fmin);
    if (c < (size_t)W / 2 || c + W / 2 + lagMax + 1 >= x.size()) { *clarity = 0; return 0; }
    size_t s = c - W / 2;
    std::vector<float> r(lagMax + 2, 0);
    for (int lag = lagMin; lag <= lagMax; ++lag)
    {
        double num = 0, e1 = 0, e2 = 0;
        for (int k = 0; k < W; ++k) { float a = x[s + k], b = x[s + k + lag]; num += a * b; e1 += a * a; e2 += b * b; }
        r[lag] = (float)(num / (std::sqrt(e1 * e2) + 1e-12));
    }
    float best = -1; int bl = lagMin;
    for (int lag = lagMin; lag <= lagMax; ++lag) if (r[lag] > best) { best = r[lag]; bl = lag; }
    // first local peak within 90 % of the global best (avoids octave-down errors)
    for (int lag = lagMin + 1; lag < lagMax; ++lag)
        if (r[lag] >= 0.9f * best && r[lag] >= r[lag - 1] && r[lag] >= r[lag + 1]) { bl = lag; break; }
    *clarity = best;
    return (float)SR / bl;
}

// Grain grid of a sweep: boundaries and native firing frequency, from the pitch track of 'x'.
struct Grid
{
    std::vector<size_t> mark;
    std::vector<float> freq, key;
    double cutAt = 0; // > 0: the sweep turned back here (seconds) and only the part before it is used
};

static bool MakeGrid(const std::vector<float>& x, bool rising, int cyl, Grid& g, std::string* log, float span = 1.05f, bool gate = true,
                     float knownLoRpm = 0, float knownHiRpm = 0, const std::vector<std::pair<float, float>>* track = nullptr)
{
    const size_t hop = SR / 100;
    if (x.size() < (size_t)SR / 2) { Log(log, "sweep too short\n"); return false; }
    const size_t nf = x.size() / hop;
    std::vector<float> m(nf);
    size_t used = nf;
    if (track && !track->empty())
    {
        // measured speed curve: firing frequency interpolated from the given points (held beyond their ends)
        const auto& T = *track;
        for (size_t i = 0; i < nf; ++i)
        {
            const float t = (i * hop) / (float)SR;
            size_t k = 0;
            while (k + 1 < T.size() && T[k + 1].first <= t) ++k;
            if (t <= T.front().first) m[i] = T.front().second;
            else if (k + 1 >= T.size()) m[i] = T.back().second;
            else { const float u = (t - T[k].first) / std::max(1e-6f, T[k + 1].first - T[k].first); m[i] = T[k].second + (T[k + 1].second - T[k].second) * u; }
        }
        if (rising) for (size_t i = 1; i < nf; ++i) m[i] = std::max(m[i], m[i - 1]);
        else for (size_t i = 1; i < nf; ++i) m[i] = std::min(m[i], m[i - 1]);
    }
    else if (knownLoRpm > 0 && knownHiRpm > knownLoRpm)
    {
        // known linear sweep (made or rendered): firing frequency straight from the rpm line, no tracking
        const double dur = x.size() / (double)SR;
        for (size_t i = 0; i < nf; ++i)
        {
            const double u = (i * hop) / (double)SR / dur;
            const double rpm = rising ? knownLoRpm + (knownHiRpm - knownLoRpm) * u : knownHiRpm - (knownHiRpm - knownLoRpm) * u;
            m[i] = (float)(rpm * cyl / 120.0);
        }
    }
    else
    {
    // 1) continuity pitch track. It is seeded near the low-rpm end (start of accel, end of decel), where the
    //    firing frequency is the lowest strong pitch, at the first frame with a clear pitch (the very end is
    //    often silence or a fade). From there it is followed outwards both ways, each frame searched within
    //    +-'span' of the previous one. No single span suits every recording: a wide one runs away to an octave
    //    error on a noisy sweep, a narrow one loses a fast sweep. BuildPack tries several and keeps the pair
    //    of tracks that agree.
    std::vector<float> f(nf, 0);
    float cl, seedF = 0, seedCl = 0; long start = -1;
    const float seedMax = std::max(80.0f, 10.0f * cyl);
    for (long n = 8; n < (long)nf * 2 / 5; n += 5)
    {
        const long i = rising ? n : (long)nf - 1 - n;
        float v = EstimatePitch(x, i * hop, 15, seedMax, &cl, 8192);
        if (!(v > 0)) continue;
        if (cl > seedCl) { seedCl = cl; seedF = v; start = i; }
        if (cl >= 0.6f) break;
    }
    if (start < 0) { Log(log, "no pitch found at the low-rpm end\n"); return false; }
    for (int dir = 1; dir >= -1; dir -= 2)
    {
        float prev = seedF; int miss = 0;
        for (long i = start; i >= 0 && i < (long)nf; i += dir)
        {
            // after unclear frames the pitch may have moved on: search a little wider for each one missed
            const float w = span + (gate ? 0.01f * std::min(miss, 10) : 0.0f);
            int W = std::max(2048, std::min(8192, (int)(4 * SR / prev)));
            float v = EstimatePitch(x, i * hop, prev / w, prev * w, &cl, W);
            if (v > 0 && (!gate || cl > 0.3f)) { prev = v; miss = 0; } else ++miss; // gate: skip unclear frames
            f[i] = prev;
        }
    }
    // 2) median filter, then force monotone
    for (size_t i = 0; i < nf; ++i)
    {
        std::vector<float> w;
        for (int k = -7; k <= 7; ++k) { long j = (long)i + k; if (j >= 0 && j < (long)nf) w.push_back(f[j]); }
        std::nth_element(w.begin(), w.begin() + w.size() / 2, w.end()); m[i] = w[w.size() / 2];
    }
    // a sweep that turns back for more than 0.3 s (a gear change) is used up to there
    float run = m[0]; int back = 0;
    for (size_t i = 1; i < nf; ++i)
    {
        run = rising ? std::max(run, m[i]) : std::min(run, m[i]);
        bool turned = rising ? m[i] < 0.8f * run : m[i] > 1.25f * run;
        back = turned ? back + 1 : 0;
        if (back >= 30) { used = i - 29; g.cutAt = used * hop / (double)SR; break; }
    }
    if (rising) for (size_t i = 1; i < nf; ++i) m[i] = std::max(m[i], m[i - 1]);
    else for (size_t i = 1; i < nf; ++i) m[i] = std::min(m[i], m[i - 1]);
    }
    const size_t limit = std::min(x.size() - SR / 10, used * hop);
    // 3) grain marks by integrating the curve, one engine cycle (cyl firing periods) at a time
    size_t p = SR / 20;
    while (p < limit)
    {
        size_t fi = std::min(nf - 1, p / hop);
        float fr = m[fi];
        size_t fm = std::min(nf - 1, (size_t)(p + cyl * SR / fr / 2) / hop);
        fr = 0.5f * (fr + m[fm]);
        g.mark.push_back(p); g.freq.push_back(fr);
        p += (size_t)(cyl * SR / fr);
    }
    const size_t N = g.mark.size();
    if (N < 4) { Log(log, "too few grains\n"); return false; }
    // 4) key = frequency implied by the grain's own length, 5-grain average, monotone
    g.key.resize(N);
    for (size_t i = 0; i < N; ++i)
    {
        double a = 0; int n = 0;
        for (long k = (long)i - 2; k <= (long)i + 2; ++k) if (k >= 0 && k + 1 < (long)N) { a += cyl * (double)SR / ((double)g.mark[k + 1] - (double)g.mark[k]); ++n; }
        g.key[i] = n ? (float)(a / n) : g.freq[i];
    }
    for (size_t i = 1; i < N; ++i) g.key[i] = rising ? std::max(g.key[i], g.key[i - 1] + 1e-4f) : std::min(g.key[i], g.key[i - 1] - 1e-4f);
    return true;
}

// Fills a sweep from a recording and a grain grid: samples, marks, keys and level normalisation.
static void FillSweep(const std::vector<float>& x, const Grid& g, int cyl, Sweep& s)
{
    size_t N = g.mark.size();
    while (N > 0 && g.mark[N - 1] >= x.size()) --N; // a slightly shorter recording of the same take
    std::vector<float> norm(N);
    for (size_t i = 0; i < N; ++i)
    {
        int per = (int)(cyl * SR / g.freq[i]);
        long p = (long)g.mark[i];
        double e = 0; int n = 0;
        for (long k = p - per; k < p + per; ++k) if (k >= 0 && k < (long)x.size()) { e += x[k] * x[k]; ++n; }
        norm[i] = (float)(1.0 / (std::sqrt(e / std::max(1, n)) + 1e-4));
    }
    // per-grain level normalisation, smoothed over +-6 grains
    s.gain.assign(N, 0);
    for (size_t i = 0; i < N; ++i)
    {
        double a = 0; int n = 0;
        for (long k = (long)i - 6; k <= (long)i + 6; ++k) if (k >= 0 && k < (long)N) { a += norm[k]; ++n; }
        s.gain[i] = kReferenceRms * (float)(a / n);
    }
    double e = 0; for (float v : x) e += v * v;
    s.flatGain = kReferenceRms / (float)(std::sqrt(e / x.size()) + 1e-6);
    s.x.resize(x.size());
    for (size_t k = 0; k < x.size(); ++k) s.x[k] = (int16_t)std::lround(std::max(-1.0f, std::min(32767.0f / 32768.0f, x[k])) * 32768.0f);
    s.mark.resize(N);
    for (size_t i = 0; i < N; ++i) s.mark[i] = (uint32_t)g.mark[i];
    s.key.assign(g.key.begin(), g.key.begin() + N);
}

bool AnalyseSweep(const std::vector<float>& x, bool rising, int cyl, Sweep& s, std::string* log)
{
    Grid g;
    if (!MakeGrid(x, rising, cyl, g, log)) return false;
    FillSweep(x, g, cyl, s);
    Log(log, "%s sweep: %d grains, %.1f..%.1f Hz firing\n", rising ? "on-load" : "off-load", s.NumGrains(), s.key.front(), s.key.back());
    return true;
}

bool AnalyseSweepPair(const std::vector<float>& engine, const std::vector<float>& exhaust, bool rising, int cyl, Sweep& e, Sweep& x, std::string* log)
{
    // engine and exhaust of one take share one grain grid, tracked on their mix, so the two layers stay
    // locked to each other the way they were recorded
    std::vector<float> mix(std::min(engine.size(), exhaust.size()));
    for (size_t k = 0; k < mix.size(); ++k) mix[k] = 0.5f * (engine[k] + exhaust[k]);
    Grid g;
    if (!MakeGrid(mix, rising, cyl, g, log)) return false;
    FillSweep(engine, g, cyl, e);
    FillSweep(exhaust, g, cyl, x);
    Log(log, "%s sweeps (engine + exhaust, shared grid): %d grains, %.1f..%.1f Hz firing\n", rising ? "on-load" : "off-load", e.NumGrains(), e.key.front(), e.key.back());
    return true;
}
float MeasureIdleFiring(const std::vector<float>& y, float fLo)
{
    // Summary autocorrelation over the whole idle recording. Idle often shows several strong periodicities
    // (half orders, 3/2 partials), so take the strong peak closest to the bottom of the sweeps.
    const int W = 2048, lagMin = (int)(SR / (1.3f * fLo)), lagMax = (int)(SR / (0.7f * fLo));
    std::vector<double> acf(lagMax + 2, 0.0);
    int frames = 0;
    for (size_t c = SR / 4; c + W + lagMax + 1 < y.size() && c + SR / 4 < y.size(); c += SR / 50, ++frames)
        for (int lag = lagMin; lag <= lagMax; ++lag)
        {
            double num = 0, e1 = 0, e2 = 0;
            for (int k = 0; k < W; k += 2) { float a = y[c + k], b = y[c + k + lag]; num += a * b; e1 += a * a; e2 += b * b; }
            acf[lag] += num / (std::sqrt(e1 * e2) + 1e-12);
        }
    if (!frames) return fLo;
    double best = -1e30;
    for (int lag = lagMin; lag <= lagMax; ++lag) best = std::max(best, acf[lag]);
    float pick = fLo; double bd = 1e30;
    for (int lag = lagMin + 1; lag < lagMax; ++lag)
        if (acf[lag] >= 0.6 * best && acf[lag] >= acf[lag - 1] && acf[lag] >= acf[lag + 1])
        {
            // parabolic peak interpolation
            double a = acf[lag - 1], b = acf[lag], c = acf[lag + 1], den = a - 2 * b + c;
            double l = lag + (std::fabs(den) > 1e-12 ? 0.5 * (a - c) / den : 0.0);
            float f = (float)(SR / l);
            double d = std::fabs(std::log(f / fLo));
            if (d < bd) { bd = d; pick = f; }
        }
    return pick;
}
std::vector<int16_t> MakeIdleLoop(const std::vector<float>& y0)
{
    const size_t X = SR / 10, N = y0.size();
    if (N < 3 * X) return {};
    double e = 0; for (float s : y0) e += s * s;
    float g = kReferenceRms / (float)(std::sqrt(e / N) + 1e-6);
    std::vector<int16_t> loop(N - X);
    for (size_t k = 0; k < N - X; ++k)
    {
        float v;
        if (k < N - 2 * X) v = y0[k + X];
        else { size_t j = k - (N - 2 * X); float w = 0.5f - 0.5f * std::cos(3.14159265f * j / X); v = y0[k + X] * (1 - w) + y0[j] * w; }
        loop[k] = (int16_t)std::lround(std::max(-1.0f, std::min(32767.0f / 32768.0f, v * g)) * 32768.0f);
    }
    return loop;
}

// Cuts the quiet lead-in and tail (more than 30 dB under the loud part) off a sweep, the same way on both layers.
static void TrimQuietEnds(std::vector<float>& e, std::vector<float>& x, const char* what, std::string* log)
{
    const size_t hop = SR / 20, nf = e.size() / hop;
    if (nf < 10) return;
    std::vector<float> db(nf);
    for (size_t i = 0; i < nf; ++i)
    {
        double s = 0;
        for (size_t k = 0; k < hop; ++k) { float v = e[i * hop + k]; if (i * hop + k < x.size()) v = 0.5f * (v + x[i * hop + k]); s += v * v; }
        db[i] = (float)(10 * std::log10(s / hop + 1e-20));
    }
    std::vector<float> sorted = db; std::sort(sorted.begin(), sorted.end());
    const float thr = sorted[nf * 9 / 10] - 30;
    size_t a = 0, b = nf;
    while (a < nf && db[a] < thr) ++a;
    while (b > a && db[b - 1] < thr) --b;
    if (b - a < 10 || (a <= 1 && b + 1 >= nf)) return;
    const size_t s0 = a > 0 ? (a - 1) * hop : 0, s1 = std::min(e.size(), (b + 1) * hop);
    Log(log, "%s: quiet ends cut, %.2f..%.2f s of %.2f s kept\n", what, s0 / (double)SR, s1 / (double)SR, e.size() / (double)SR);
    if (!x.empty()) { x.resize(std::min(x.size(), s1)); x.erase(x.begin(), x.begin() + std::min(x.size(), s0)); }
    e.resize(s1); e.erase(e.begin(), e.begin() + s0);
}

bool BuildPack(const PackSources& src0, int cylinders, const std::string& name, Pack& out, std::string* log)
{
    PackSources src = src0;
    const bool tracked = !src.accTrack.empty() && !src.decTrack.empty();
    const bool known = tracked || (src.sweepLoRpm > 0 && src.sweepHiRpm > src.sweepLoRpm);
    if (!known)
    {
        TrimQuietEnds(src.acc[0], src.acc[1], "on-load sweep", log);
        TrimQuietEnds(src.dec[0], src.dec[1], "off-load sweep", log);
    }
    else if (tracked) Log(log, "sweeps follow the given speed curves (no pitch tracking)\n");
    else Log(log, "sweeps taken as linear %.0f..%.0f rpm over their whole length (no pitch tracking)\n", src.sweepLoRpm, src.sweepHiRpm);
    out = Pack();
    out.sampleRate = SR; out.cylinders = (uint32_t)cylinders; out.name = name;
    Layer &E0 = out.layer[0], &X0 = out.layer[1];
    const bool pair = !src.acc[1].empty() && !src.dec[1].empty();
    // engine and exhaust of one take share one grain grid, tracked on their mix, so the two layers stay
    // locked to each other the way they were recorded
    auto mixOf = [&](const std::vector<float>& e, const std::vector<float>& x)
    {
        if (!pair) return e;
        std::vector<float> m(std::min(e.size(), x.size()));
        for (size_t k = 0; k < m.size(); ++k) m[k] = 0.5f * (e[k] + x[k]);
        return m;
    };
    const std::vector<float> accMix = mixOf(src.acc[0], src.acc[1]), decMix = mixOf(src.dec[0], src.dec[1]);
    // track each sweep with several search spans and keep the pair of tracks that agree best: the two sweeps
    // of one engine meet at the top and at the bottom, and neither should turn back
    static const float spans[] = { 1.05f, 1.08f, 1.12f, 1.12f };
    static const bool gates[] = { true, true, true, false };
    const int NV = 4;
    Grid ga[NV], gd[NV]; bool oka[NV], okd[NV];
    for (int k = 0; k < NV; ++k)
    {
        oka[k] = MakeGrid(accMix, true, cylinders, ga[k], nullptr, spans[k], gates[k], src.sweepLoRpm, src.sweepHiRpm, tracked ? &src.accTrack : nullptr);
        okd[k] = MakeGrid(decMix, false, cylinders, gd[k], nullptr, spans[k], gates[k], src.sweepLoRpm, src.sweepHiRpm, tracked ? &src.decTrack : nullptr);
        if (known) { for (int j = k + 1; j < NV; ++j) oka[j] = okd[j] = false; break; }
    }
    int ba = -1, bd = -1; double bestScore = 1e30;
    for (int a = 0; a < NV; ++a) for (int d = 0; d < NV; ++d)
    {
        if (!oka[a] || !okd[d]) continue;
        double sc = std::fabs(std::log2(ga[a].key.back() / gd[d].key.front())) + 0.5 * std::fabs(std::log2(ga[a].key.front() / gd[d].key.back()))
                  + (ga[a].cutAt > 0 ? 0.5 : 0) + (gd[d].cutAt > 0 ? 0.5 : 0) + 0.001 * (a + d);
        if (sc < bestScore) { bestScore = sc; ba = a; bd = d; }
    }
    if (ba < 0) { Log(log, "no usable pitch track in the sweeps\n"); return false; }
    if (ga[ba].cutAt > 0) Log(log, "note: the on-load sweep turns back at %.1f s (gear change?); only the part before it is used\n", ga[ba].cutAt);
    if (gd[bd].cutAt > 0) Log(log, "note: the off-load sweep turns back at %.1f s (gear change?); only the part before it is used\n", gd[bd].cutAt);
    FillSweep(src.acc[0], ga[ba], cylinders, E0.acc);
    FillSweep(src.dec[0], gd[bd], cylinders, E0.dec);
    if (pair) { FillSweep(src.acc[1], ga[ba], cylinders, X0.acc); FillSweep(src.dec[1], gd[bd], cylinders, X0.dec); }
    Log(log, "on-load sweep%s: %d grains, %.1f..%.1f Hz firing (search span %.0f %%)\n", pair ? "s (engine + exhaust, shared grid)" : "", E0.acc.NumGrains(), E0.acc.key.front(), E0.acc.key.back(), (spans[ba] - 1) * 100);
    Log(log, "off-load sweep%s: %d grains, %.1f..%.1f Hz firing (search span %.0f %%)\n", pair ? "s (engine + exhaust, shared grid)" : "", E0.dec.NumGrains(), E0.dec.key.front(), E0.dec.key.back(), (spans[bd] - 1) * 100);
    if (!out.layer[0].Valid()) { Log(log, "engine sweeps are required\n"); return false; }
    const Layer& E = out.layer[0];
    // the range is everything either recording covers: all of the on-load and all of the off-load sweep plays
    out.fLo = std::min(E.acc.key.front(), E.dec.key.back());
    out.fHi = std::max(E.acc.key.back(), E.dec.key.front());
    // without an idle recording, idle is the lowest speed both sweeps reach, so that both have grains for it
    out.fIdle = std::max(E.acc.key.front(), E.dec.key.back());
    {
        // the two sweeps should meet at both ends; an octave apart means one pitch track locked to a harmonic
        const float top = E.acc.key.back() / E.dec.key.front(), low = E.acc.key.front() / E.dec.key.back();
        if (top > 1.8f || top < 0.55f || low > 1.8f || low < 0.55f)
            Log(log, "warning: the sweeps do not meet (on-load %.0f..%.0f Hz, off-load %.0f..%.0f Hz): different rev ranges, or a pitch track an octave off\n",
                E.acc.key.front(), E.acc.key.back(), E.dec.key.front(), E.dec.key.back());
    }
    if (src.idle[0].size() > (size_t)SR / 2) out.fIdle = MeasureIdleFiring(src.idle[0], out.fLo);
    for (int i = 0; i < 2; ++i) if (src.idle[i].size() > (size_t)SR / 2) out.layer[i].idle = MakeIdleLoop(src.idle[i]);
    Log(log, "on-load sweep lasts %.1f s, off-load sweep %.1f s\n", (E.acc.mark.back() - E.acc.mark.front()) / (double)SR, (E.dec.mark.back() - E.dec.mark.front()) / (double)SR);
    Log(log, "sweeps cover %.1f..%.1f Hz firing = %.0f..%.0f rpm; idle %.1f Hz = %.0f rpm\n",
        out.fLo, out.fHi, out.FiringToRpm(out.fLo), out.FiringToRpm(out.fHi), out.fIdle, out.IdleRpm());
    return true;
}
} // namespace ces
