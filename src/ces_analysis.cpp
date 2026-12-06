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

float EstimatePitch(const std::vector<float>& x, size_t c, float fmin, float fmax, float* clarity)
{
    const int W = 2048;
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
};

static bool MakeGrid(const std::vector<float>& x, bool rising, int cyl, Grid& g, std::string* log)
{
    const size_t hop = SR / 100;
    if (x.size() < (size_t)SR / 2) { Log(log, "sweep too short\n"); return false; }
    const size_t nf = x.size() / hop;
    // 1) continuity pitch track, seeded at the clean low-rpm end (start of accel, end of decel),
    //    each frame searched within +-12 % of the previous estimate
    std::vector<float> f(nf, 0);
    long start = rising ? 8 : (long)nf - 12, step = rising ? 1 : -1;
    float cl, seedMax = std::max(80.0f, 10.0f * cyl);
    float prev = EstimatePitch(x, start * hop, 15, seedMax, &cl);
    if (!(prev > 0)) { Log(log, "no pitch at the low-rpm end\n"); return false; }
    for (long i = start; i >= 0 && i < (long)nf; i += step)
    {
        float v = EstimatePitch(x, i * hop, prev / 1.12f, prev * 1.12f, &cl);
        if (v > 0) prev = v;
        f[i] = prev;
    }
    for (long i = start - step; i >= 0 && i < (long)nf; i -= step) f[i] = f[start];
    // 2) median filter, then force monotone
    std::vector<float> m(nf);
    for (size_t i = 0; i < nf; ++i)
    {
        std::vector<float> w;
        for (int k = -7; k <= 7; ++k) { long j = (long)i + k; if (j >= 0 && j < (long)nf) w.push_back(f[j]); }
        std::nth_element(w.begin(), w.begin() + w.size() / 2, w.end()); m[i] = w[w.size() / 2];
    }
    if (rising) for (size_t i = 1; i < nf; ++i) m[i] = std::max(m[i], m[i - 1]);
    else for (size_t i = 1; i < nf; ++i) m[i] = std::min(m[i], m[i - 1]);
    // 3) grain marks by integrating the curve, one engine cycle (cyl firing periods) at a time
    size_t p = SR / 20;
    while (p < x.size() - SR / 10)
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

bool BuildPack(const PackSources& src, int cylinders, const std::string& name, Pack& out, std::string* log)
{
    out = Pack();
    out.sampleRate = SR; out.cylinders = (uint32_t)cylinders; out.name = name;
    Layer &E0 = out.layer[0], &X0 = out.layer[1];
    if (!src.acc[1].empty() && !src.dec[1].empty())
    {
        if (!AnalyseSweepPair(src.acc[0], src.acc[1], true, cylinders, E0.acc, X0.acc, log)) return false;
        if (!AnalyseSweepPair(src.dec[0], src.dec[1], false, cylinders, E0.dec, X0.dec, log)) return false;
    }
    else
    {
        if (!AnalyseSweep(src.acc[0], true, cylinders, E0.acc, log)) return false;
        if (!AnalyseSweep(src.dec[0], false, cylinders, E0.dec, log)) return false;
    }
    if (!out.layer[0].Valid()) { Log(log, "engine sweeps are required\n"); return false; }
    const Layer& E = out.layer[0];
    out.fLo = std::max(E.acc.key.front(), E.dec.key.back());
    out.fHi = std::min(E.acc.key.back(), E.dec.key.front());
    out.fIdle = out.fLo;
    if (src.idle[0].size() > (size_t)SR / 2) out.fIdle = MeasureIdleFiring(src.idle[0], out.fLo);
    for (int i = 0; i < 2; ++i) if (src.idle[i].size() > (size_t)SR / 2) out.layer[i].idle = MakeIdleLoop(src.idle[i]);
    Log(log, "sweeps cover %.1f..%.1f Hz firing = %.0f..%.0f rpm; idle %.1f Hz = %.0f rpm\n",
        out.fLo, out.fHi, out.FiringToRpm(out.fLo), out.FiringToRpm(out.fHi), out.fIdle, out.IdleRpm());
    return true;
}
} // namespace ces
