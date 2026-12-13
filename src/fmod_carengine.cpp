// FMOD DSP plugin (generator): granular car engine driven by RPM and Load, fed by an engine pack (.ces).
#include "ces_synth.h"
#include "fmod.hpp"
#include <atomic>
#include <cstdio>
#include <map>
#include <mutex>
#include <string>

extern "C" {
F_EXPORT FMOD_DSP_DESCRIPTION* F_CALL FMODGetDSPDescription();
}

namespace
{
enum
{
    P_RPM, P_LOAD, P_VOLUME, P_BALANCE, P_WIDTH,
    P_BLEND_START, P_BLEND_END, P_PARTIAL, P_FULL_AT, P_OFFLOAD_DB, P_LOAD_MS, P_RPM_MS,
    P_CROSSFADE, P_WINDOW, P_RPM_RANGE_DB, P_IDLE_START, P_IDLE_WIDTH, P_IDLE_DB, P_PITCH,
    P_NORMALIZE, P_IDLE_RATIO, P_DATA,
    // added after Engine Data, at the end, so saved events keep the indices of the parameters they already have
    P_LAYER_LOCK,
    P_FLOW,
    P_COUNT
};

// Packs are shared between instances that load the same data (every car of one model plays one copy).
std::mutex gCacheMutex;
std::map<unsigned long long, std::weak_ptr<const ces::Pack>> gCache;

unsigned long long Fingerprint(const unsigned char* p, size_t n)
{
    unsigned long long h = 1469598103934665603ull ^ n;
    auto mix = [&](unsigned char c) { h ^= c; h *= 1099511628211ull; };
    for (size_t i = 0; i < n && i < 4096; ++i) mix(p[i]);
    for (size_t i = 4096; i < n; i += 997) mix(p[i]);
    for (size_t i = n > 4096 ? n - 4096 : 0; i < n; ++i) mix(p[i]);
    return h;
}

std::shared_ptr<const ces::Pack> LoadPack(const void* data, size_t size, std::string* error)
{
    unsigned long long key = Fingerprint((const unsigned char*)data, size);
    std::lock_guard<std::mutex> lock(gCacheMutex);
    auto it = gCache.find(key);
    if (it != gCache.end())
        if (auto sp = it->second.lock()) return sp;
    auto pack = std::make_shared<ces::Pack>();
    if (!ces::ReadPack(data, size, *pack, error)) return nullptr;
    for (auto i = gCache.begin(); i != gCache.end();) i = i->second.expired() ? gCache.erase(i) : std::next(i);
    gCache[key] = pack;
    return pack;
}

struct State
{
    ces::Synth synth;
    ces::Params params;
    std::mutex pendingMutex;
    std::shared_ptr<const ces::Pack> pending;
    std::atomic<bool> hasPending{ false };
    std::string packName = "(none)";
};

State* Get(FMOD_DSP_STATE* dsp) { return (State*)dsp->plugindata; }

FMOD_RESULT F_CALL Create(FMOD_DSP_STATE* dsp)
{
    State* s = new (std::nothrow) State();
    if (!s) return FMOD_ERR_MEMORY;
    dsp->plugindata = s;
    int rate = 48000;
    if (FMOD_DSP_GETSAMPLERATE(dsp, &rate) == FMOD_OK) s->synth.SetSampleRate(rate);
    FMOD_DSP_SETOUTPUTFORMAT(dsp, 2, FMOD_SPEAKERMODE_STEREO);
    return FMOD_OK;
}

FMOD_RESULT F_CALL Release(FMOD_DSP_STATE* dsp)
{
    delete Get(dsp);
    dsp->plugindata = nullptr;
    return FMOD_OK;
}

FMOD_RESULT F_CALL Reset(FMOD_DSP_STATE* dsp)
{
    Get(dsp)->synth.Reset();
    return FMOD_OK;
}

FMOD_RESULT F_CALL Process(FMOD_DSP_STATE* dsp, unsigned int length, const FMOD_DSP_BUFFER*, const FMOD_DSP_BUFFER* out)
{
    State* s = Get(dsp);
    if (s->hasPending.load(std::memory_order_acquire))
    {
        std::unique_lock<std::mutex> lock(s->pendingMutex, std::try_to_lock);
        if (lock.owns_lock())
        {
            s->synth.SetPack(std::move(s->pending));
            s->pending.reset();
            s->hasPending.store(false, std::memory_order_release);
        }
    }
    s->synth.Process(out->buffer, (int)length, out->numchannels, s->params);
    return FMOD_OK;
}

ces::Params& P(FMOD_DSP_STATE* dsp) { return Get(dsp)->params; }

FMOD_RESULT F_CALL SetFloat(FMOD_DSP_STATE* dsp, int index, float v)
{
    ces::Params& p = P(dsp);
    switch (index)
    {
    case P_RPM: p.rpmRatio = v; break;
    case P_IDLE_RATIO: p.idleRatio = v; break;
    case P_LOAD: p.load = v; break;
    case P_VOLUME: p.volumeDb = v; break;
    case P_BALANCE: p.balance = v; break;
    case P_WIDTH: p.width = v; break;
    case P_BLEND_START: p.blendStart = v; break;
    case P_BLEND_END: p.blendEnd = v; break;
    case P_PARTIAL: p.partialLevel = v; break;
    case P_FULL_AT: p.fullLoadAt = v; break;
    case P_OFFLOAD_DB: p.offLoadDb = v; break;
    case P_LOAD_MS: p.loadSmoothMs = v; break;
    case P_RPM_MS: p.rpmSmoothMs = v; break;
    case P_CROSSFADE: p.crossfade = v; break;
    case P_RPM_RANGE_DB: p.rpmLevelRangeDb = v; break;
    case P_IDLE_START: p.idleFadeStart = v; break;
    case P_IDLE_WIDTH: p.idleFadeWidth = v; break;
    case P_IDLE_DB: p.idleLevelDb = v; break;
    case P_PITCH: p.pitchCents = v; break;
    default: return FMOD_ERR_INVALID_PARAM;
    }
    return FMOD_OK;
}

FMOD_RESULT F_CALL GetFloat(FMOD_DSP_STATE* dsp, int index, float* v, char* str)
{
    const ces::Params& p = P(dsp);
    const char* fmt = "%.2f";
    switch (index)
    {
    case P_RPM: *v = p.rpmRatio; fmt = "%.3f"; break;
    case P_IDLE_RATIO: *v = p.idleRatio; fmt = "%.3f"; break;
    case P_LOAD: *v = p.load; break;
    case P_VOLUME: *v = p.volumeDb; fmt = "%.1f dB"; break;
    case P_BALANCE: *v = p.balance; break;
    case P_WIDTH: *v = p.width; break;
    case P_BLEND_START: *v = p.blendStart; break;
    case P_BLEND_END: *v = p.blendEnd; break;
    case P_PARTIAL: *v = p.partialLevel; break;
    case P_FULL_AT: *v = p.fullLoadAt; break;
    case P_OFFLOAD_DB: *v = p.offLoadDb; fmt = "%.1f dB"; break;
    case P_LOAD_MS: *v = p.loadSmoothMs; fmt = "%.0f ms"; break;
    case P_RPM_MS: *v = p.rpmSmoothMs; fmt = "%.0f ms"; break;
    case P_CROSSFADE: *v = p.crossfade; break;
    case P_RPM_RANGE_DB: *v = p.rpmLevelRangeDb; fmt = "%.1f dB"; break;
    case P_IDLE_START: *v = p.idleFadeStart; fmt = "%.3f"; break;
    case P_IDLE_WIDTH: *v = p.idleFadeWidth; fmt = "%.3f"; break;
    case P_IDLE_DB: *v = p.idleLevelDb; fmt = "%.1f dB"; break;
    case P_PITCH: *v = p.pitchCents; fmt = "%.0f ct"; break;
    default: return FMOD_ERR_INVALID_PARAM;
    }
    if (str) std::snprintf(str, FMOD_DSP_GETPARAM_VALUESTR_LENGTH, fmt, *v);
    return FMOD_OK;
}

FMOD_RESULT F_CALL SetInt(FMOD_DSP_STATE* dsp, int index, int v)
{
    if (index != P_WINDOW) return FMOD_ERR_INVALID_PARAM;
    P(dsp).loopWindow = v;
    return FMOD_OK;
}

FMOD_RESULT F_CALL GetInt(FMOD_DSP_STATE* dsp, int index, int* v, char* str)
{
    if (index != P_WINDOW) return FMOD_ERR_INVALID_PARAM;
    *v = P(dsp).loopWindow;
    if (str) std::snprintf(str, FMOD_DSP_GETPARAM_VALUESTR_LENGTH, "%d", *v);
    return FMOD_OK;
}

FMOD_RESULT F_CALL SetBool(FMOD_DSP_STATE* dsp, int index, FMOD_BOOL v)
{
    if (index == P_NORMALIZE) P(dsp).grainNormalize = v != 0;
    else if (index == P_LAYER_LOCK) P(dsp).layerLock = v != 0;
    else if (index == P_FLOW) P(dsp).flow = v != 0;
    else return FMOD_ERR_INVALID_PARAM;
    return FMOD_OK;
}

FMOD_RESULT F_CALL GetBool(FMOD_DSP_STATE* dsp, int index, FMOD_BOOL* v, char* str)
{
    if (index == P_NORMALIZE) *v = P(dsp).grainNormalize;
    else if (index == P_LAYER_LOCK) *v = P(dsp).layerLock;
    else if (index == P_FLOW) *v = P(dsp).flow;
    else return FMOD_ERR_INVALID_PARAM;
    if (str) std::snprintf(str, FMOD_DSP_GETPARAM_VALUESTR_LENGTH, "%s", *v ? "On" : "Off");
    return FMOD_OK;
}

FMOD_RESULT F_CALL SetData(FMOD_DSP_STATE* dsp, int index, void* data, unsigned int length)
{
    if (index != P_DATA) return FMOD_ERR_INVALID_PARAM;
    State* s = Get(dsp);
    std::shared_ptr<const ces::Pack> pack;
    std::string name = "(none)";
    if (data && length)
    {
        std::string error;
        pack = LoadPack(data, length, &error);
        if (!pack)
        {
            FMOD_DSP_LOG(dsp, FMOD_DEBUG_LEVEL_WARNING, "CarEngineSynthesizer", "Engine Data rejected: %s", error.c_str());
            return FMOD_ERR_FORMAT;
        }
        char buf[96];
        std::snprintf(buf, sizeof buf, "%s (%u cyl)", pack->name.c_str(), pack->cylinders);
        name = buf;
    }
    std::lock_guard<std::mutex> lock(s->pendingMutex);
    s->pending = std::move(pack);
    s->packName = name;
    s->hasPending.store(true, std::memory_order_release);
    return FMOD_OK;
}

FMOD_RESULT F_CALL GetData(FMOD_DSP_STATE* dsp, int index, void** data, unsigned int* length, char* str)
{
    if (index != P_DATA) return FMOD_ERR_INVALID_PARAM;
    State* s = Get(dsp);
    *data = nullptr; *length = 0;
    if (str)
    {
        std::lock_guard<std::mutex> lock(s->pendingMutex);
        std::snprintf(str, FMOD_DSP_GETPARAM_VALUESTR_LENGTH, "%s", s->packName.c_str());
    }
    return FMOD_OK;
}
} // namespace

extern "C" F_EXPORT FMOD_DSP_DESCRIPTION* F_CALL FMODGetDSPDescription()
{
    static FMOD_DSP_PARAMETER_DESC* params[P_COUNT];
    static FMOD_DSP_DESCRIPTION desc;
    static bool init = false;
    if (init) return &desc;
    init = true;

    FMOD_DSP_DECLARE_PARAMDESC_FLOAT(rpm, "RPM Ratio", "Engine speed as a fraction of the redline (rpm / redline). 1 = top of the recording, up to 1.05 just before the limiter.", "", 0, ces::kMaxRpmRatio, 0.1f);
    FMOD_DSP_DECLARE_PARAMDESC_FLOAT(load, "Load", "Throttle load. 0 = closed throttle (off-load sweep), 1 = full load (on-load sweep).", "", 0, 1, 0);
    FMOD_DSP_DECLARE_PARAMDESC_FLOAT(volume, "Volume", "Output level.", "dB", -80, 10, 0);
    FMOD_DSP_DECLARE_PARAMDESC_FLOAT(balance, "Balance", "-1 engine only, 0 engine and exhaust, +1 exhaust only.", "", -1, 1, 0);
    FMOD_DSP_DECLARE_PARAMDESC_FLOAT(width, "Width", "Engine panned left and exhaust right by this much.", "", 0, 1, 0.2f);
    FMOD_DSP_DECLARE_PARAMDESC_FLOAT(blendStart, "Blend Start", "Load where the off-load to on-load crossfade starts.", "", 0, 1, 0.08f);
    FMOD_DSP_DECLARE_PARAMDESC_FLOAT(blendEnd, "Blend End", "Load where the off-load to on-load crossfade ends. A wide crossfade plays both sweeps at once and can sound phasey.", "", 0, 1, 0.25f);
    FMOD_DSP_DECLARE_PARAMDESC_FLOAT(partial, "Partial Level", "On-load level at the end of the crossfade, relative to full load.", "", 0, 1, 0.6f);
    FMOD_DSP_DECLARE_PARAMDESC_FLOAT(fullAt, "Full Load At", "Load at and above which the on-load sweep plays at full level.", "", 0.05f, 1, 0.6f);
    FMOD_DSP_DECLARE_PARAMDESC_FLOAT(offDb, "Off-Load Level", "Level of the off-load sweep.", "dB", -40, 6, -6);
    FMOD_DSP_DECLARE_PARAMDESC_FLOAT(loadMs, "Load Smoothing", "Time constant of the load follower.", "ms", 0, 2000, 150);
    FMOD_DSP_DECLARE_PARAMDESC_FLOAT(rpmMs, "RPM Smoothing", "Time constant of the RPM follower.", "ms", 0, 1000, 30);
    FMOD_DSP_DECLARE_PARAMDESC_FLOAT(xfade, "Crossfade", "Grain crossfade as a fraction of a grain. Wider is smoother but echoes.", "", 0.05f, 0.5f, 0.25f);
    FMOD_DSP_DECLARE_PARAMDESC_INT(window, "Loop Window", "Grains the player may drift before it skips ahead or loops back while the RPM holds.", "grains", 1, 16, 2, false);
    FMOD_DSP_DECLARE_PARAMDESC_FLOAT(rangeDb, "RPM Level Range", "Level rise from idle to the top of the sweeps.", "dB", 0, 30, 10);
    FMOD_DSP_DECLARE_PARAMDESC_FLOAT(idleStart, "Idle Fade Start", "RPM Ratio above Idle Ratio where the idle loop starts fading out.", "", -0.1f, 0.5f, 0.02f);
    FMOD_DSP_DECLARE_PARAMDESC_FLOAT(idleWidth, "Idle Fade Width", "RPM Ratio range over which the idle loop fades out.", "", 0.005f, 0.5f, 0.07f);
    FMOD_DSP_DECLARE_PARAMDESC_FLOAT(idleDb, "Idle Level", "Level of the idle loop.", "dB", -40, 12, 0);
    FMOD_DSP_DECLARE_PARAMDESC_FLOAT(pitch, "Pitch", "Pitch offset.", "cents", -1200, 1200, 0);
    static const char* onOff[2] = { "Off", "On" };
    FMOD_DSP_DECLARE_PARAMDESC_BOOL(normalize, "Grain Normalize", "Level-normalise every grain (off: keep the recording's own level changes).", onOff, true);
    FMOD_DSP_DECLARE_PARAMDESC_FLOAT(idleRatio, "Idle Ratio", "RPM Ratio at idle (idle rpm / redline). It plays the recording's idle.", "", 0, 0.5f, 0.1f);
    FMOD_DSP_DECLARE_PARAMDESC_DATA(data, "Engine Data", "Engine pack (.ces) made with cespack.", FMOD_DSP_PARAMETER_DATA_TYPE_USER);
    FMOD_DSP_DECLARE_PARAMDESC_BOOL(layerLock, "Layer Lock", "Engine and exhaust of one take (one grain grid) play the same grains, picked on the engine layer, so they do not cancel each other. Needs the engine and exhaust events to start together.", onOff, false);
    FMOD_DSP_DECLARE_PARAMDESC_BOOL(flow, "Flow", "While the RPM moves, play the recording in its own order: the next cycle, or a cycle again / skipped when the RPM moves slower / faster than the recording. Off: grains are shuffled or caught up in bursts.", onOff, false);

    FMOD_DSP_PARAMETER_DESC* list[P_COUNT] = { &rpm, &load, &volume, &balance, &width, &blendStart, &blendEnd, &partial, &fullAt,
        &offDb, &loadMs, &rpmMs, &xfade, &window, &rangeDb, &idleStart, &idleWidth, &idleDb, &pitch, &normalize, &idleRatio, &data, &layerLock, &flow };
    for (int i = 0; i < P_COUNT; ++i) params[i] = list[i];

    desc.pluginsdkversion = FMOD_PLUGIN_SDK_VERSION;
    std::snprintf(desc.name, sizeof desc.name, "%s", "Wimblesoft CarEngine");
    desc.version = 0x00020000;
    desc.mode = FMOD_DSP_MODE_GENERATOR;
    desc.outchannels = 2;
    desc.create = Create;
    desc.release = Release;
    desc.reset = Reset;
    desc.process = Process;
    desc.numparameters = P_COUNT;
    desc.paramdesc = params;
    desc.setparameterfloat = SetFloat;
    desc.setparameterint = SetInt;
    desc.setparameterbool = SetBool;
    desc.setparameterdata = SetData;
    desc.getparameterfloat = GetFloat;
    desc.getparameterint = GetInt;
    desc.getparameterbool = GetBool;
    desc.getparameterdata = GetData;
    return &desc;
}
