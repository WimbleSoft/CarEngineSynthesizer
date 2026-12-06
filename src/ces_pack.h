// CarEngineSynthesizer engine pack (.ces): recordings plus their offline analysis.
//
// A pack holds two layers (0 = engine, 1 = exhaust). Each layer has an on-load sweep (ACCEL),
// an off-load sweep (DECEL) and an idle loop. Each sweep is cut into grains of one full engine
// cycle (as many firing periods as the engine has cylinders); grain i is the source slice
// [mark[i], mark[i+1]). key[i] is the firing frequency in Hz that grain plays at natively,
// gain[i] brings it to the pack's reference level.
//
// File layout (little endian), see CesWritePack / CesReadPack:
//   "CES1" u32 version u32 sampleRate u32 cylinders f32 fIdle f32 fLo f32 fHi char name[64]
//   for layer in 0..1:  sweep acc, sweep dec, u32 nIdle, i16 idle[nIdle]
//   sweep: u32 nSamples u32 nMarks f32 flatGain i16 x[nSamples] u32 mark[nMarks] f32 key[nMarks] f32 gain[nMarks]
#pragma once
#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

namespace ces
{
static const uint32_t kPackVersion = 1;
static const float kReferenceRms = 0.1f; // every grain and the idle loop are brought to this RMS

struct Sweep
{
    std::vector<int16_t> x;      // mono PCM at the pack sample rate
    std::vector<uint32_t> mark;  // grain boundaries
    std::vector<float> key;      // native firing frequency of each grain (Hz), monotone
    std::vector<float> gain;     // per-grain level normalisation (smoothed), to kReferenceRms
    float flatGain = 1;          // one gain for the whole sweep (used when per-grain normalisation is off)

    int NumGrains() const { return mark.size() >= 2 ? (int)mark.size() - 1 : 0; }
    float At(long i) const { return x[(size_t)i] * (1.0f / 32768.0f); }
};

struct Layer
{
    Sweep acc, dec;
    std::vector<int16_t> idle; // seamless loop, already at kReferenceRms
    bool Valid() const { return acc.NumGrains() > 2 && dec.NumGrains() > 2; }
};

struct Pack
{
    uint32_t sampleRate = 48000;
    uint32_t cylinders = 4;
    float fIdle = 0, fLo = 0, fHi = 0; // firing frequency of the idle loop and the range both sweeps cover
    std::string name;
    Layer layer[2];

    float IdleRpm() const { return fIdle * 120.0f / (float)cylinders; }
    float FiringToRpm(float f) const { return f * 120.0f / (float)cylinders; }
    float RpmToFiring(float rpm) const { return rpm * (float)cylinders / 120.0f; }
};

namespace detail
{
struct Reader
{
    const uint8_t* p; size_t n, at = 0; bool ok = true;
    template <class T> T Get() { T v{}; if (at + sizeof(T) > n) { ok = false; return v; } std::memcpy(&v, p + at, sizeof(T)); at += sizeof(T); return v; }
    template <class T> void Array(std::vector<T>& v, uint32_t count)
    {
        if (!ok || (uint64_t)count * sizeof(T) > n - at) { ok = false; return; }
        v.resize(count);
        if (count) std::memcpy(v.data(), p + at, count * sizeof(T));
        at += count * sizeof(T);
    }
};
struct Writer
{
    std::vector<uint8_t> b;
    template <class T> void Put(const T& v) { const uint8_t* q = (const uint8_t*)&v; b.insert(b.end(), q, q + sizeof(T)); }
    template <class T> void Array(const std::vector<T>& v) { const uint8_t* q = (const uint8_t*)v.data(); b.insert(b.end(), q, q + v.size() * sizeof(T)); }
};
inline void ReadSweep(Reader& r, Sweep& s)
{
    uint32_t ns = r.Get<uint32_t>(), nm = r.Get<uint32_t>();
    s.flatGain = r.Get<float>();
    r.Array(s.x, ns); r.Array(s.mark, nm); r.Array(s.key, nm); r.Array(s.gain, nm);
    if (!r.ok) return;
    for (uint32_t m : s.mark) if (m >= ns) { r.ok = false; return; } // grains must lie inside the recording
}
inline void WriteSweep(Writer& w, const Sweep& s)
{
    w.Put((uint32_t)s.x.size()); w.Put((uint32_t)s.mark.size()); w.Put(s.flatGain);
    w.Array(s.x); w.Array(s.mark); w.Array(s.key); w.Array(s.gain);
}
} // namespace detail

inline bool ReadPack(const void* data, size_t size, Pack& out, std::string* error = nullptr)
{
    detail::Reader r{ (const uint8_t*)data, size };
    char magic[4];
    for (char& c : magic) c = r.Get<char>();
    if (!r.ok || std::memcmp(magic, "CES1", 4)) { if (error) *error = "not a CarEngineSynthesizer pack"; return false; }
    if (r.Get<uint32_t>() != kPackVersion) { if (error) *error = "unsupported pack version"; return false; }
    out.sampleRate = r.Get<uint32_t>(); out.cylinders = r.Get<uint32_t>();
    out.fIdle = r.Get<float>(); out.fLo = r.Get<float>(); out.fHi = r.Get<float>();
    char nm[64]; for (char& c : nm) c = r.Get<char>(); nm[63] = 0; out.name = nm;
    for (Layer& L : out.layer)
    {
        detail::ReadSweep(r, L.acc); detail::ReadSweep(r, L.dec);
        r.Array(L.idle, r.Get<uint32_t>());
    }
    if (!r.ok || out.sampleRate < 8000 || out.cylinders < 1 || out.cylinders > 16 || !(out.fIdle > 0) || !(out.fHi > out.fLo) || !out.layer[0].Valid())
    {
        if (error) *error = "truncated or inconsistent pack";
        return false;
    }
    return true;
}

inline std::vector<uint8_t> WritePack(const Pack& p)
{
    detail::Writer w;
    w.b.insert(w.b.end(), { 'C', 'E', 'S', '1' });
    w.Put(kPackVersion); w.Put(p.sampleRate); w.Put(p.cylinders); w.Put(p.fIdle); w.Put(p.fLo); w.Put(p.fHi);
    char nm[64] = {}; std::strncpy(nm, p.name.c_str(), 63);
    for (char c : nm) w.Put(c);
    for (const Layer& L : p.layer)
    {
        detail::WriteSweep(w, L.acc); detail::WriteSweep(w, L.dec);
        w.Put((uint32_t)L.idle.size()); w.Array(L.idle);
    }
    return w.b;
}
} // namespace ces
