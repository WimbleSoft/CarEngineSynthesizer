// cesfmod: loads the plugin DLL into the FMOD core API, lists its parameters and renders the
// cesrender scenario through it to a WAV (FMOD's non-real-time WAV writer).
//   cesfmod <plugin.dll> <pack.ces> <out.wav>
#include "../src/ces_pack.h"
#include "fmod.hpp"
#include "fmod_errors.h"
#include <cstdio>
#include <cstring>
#include <vector>

#define CHECK(x) do { FMOD_RESULT r_ = (x); if (r_ != FMOD_OK) { std::printf("FAIL %s: %s\n", #x, FMOD_ErrorString(r_)); return 1; } } while (0)

int main(int argc, char** argv)
{
    if (argc < 4) { std::printf("usage: cesfmod <plugin.dll> <pack.ces> <out.wav>\n"); return 2; }
    FILE* f = std::fopen(argv[2], "rb");
    if (!f) { std::printf("cannot open %s\n", argv[2]); return 1; }
    std::vector<char> data;
    { char b[65536]; size_t n; while ((n = std::fread(b, 1, sizeof b, f)) > 0) data.insert(data.end(), b, b + n); std::fclose(f); }

    FMOD::System* sys = nullptr;
    CHECK(FMOD::System_Create(&sys));
    CHECK(sys->setOutput(FMOD_OUTPUTTYPE_WAVWRITER_NRT));
    CHECK(sys->setSoftwareFormat(48000, FMOD_SPEAKERMODE_STEREO, 0));
    CHECK(sys->setDSPBufferSize(1024, 4));
    CHECK(sys->init(32, FMOD_INIT_NORMAL, (void*)argv[3]));
    unsigned int handle = 0;
    CHECK(sys->loadPlugin(argv[1], &handle));
    const FMOD_DSP_DESCRIPTION* desc = nullptr;
    CHECK(sys->getDSPInfoByPlugin(handle, &desc));
    std::printf("plugin '%s' %x, %d parameters\n", desc->name, desc->version, desc->numparameters);
    int iRpm = -1, iLoad = -1, iData = -1;
    for (int i = 0; i < desc->numparameters; ++i)
    {
        const FMOD_DSP_PARAMETER_DESC* p = desc->paramdesc[i];
        std::printf("  [%2d] %-16s %s\n", i, p->name, p->label);
        if (!std::strcmp(p->name, "RPM Ratio")) iRpm = i;
        if (!std::strcmp(p->name, "Load")) iLoad = i;
        if (!std::strcmp(p->name, "Engine Data")) iData = i;
    }
    if (iRpm < 0 || iLoad < 0 || iData < 0) { std::printf("missing RPM Ratio, Load or Engine Data\n"); return 1; }
    FMOD::DSP* dsp = nullptr;
    CHECK(sys->createDSPByPlugin(handle, &dsp));
    CHECK(dsp->setParameterData(iData, data.data(), (unsigned int)data.size()));
    char name[FMOD_DSP_GETPARAM_VALUESTR_LENGTH] = {};
    void* dp = nullptr; unsigned int dl = 0;
    dsp->getParameterData(iData, &dp, &dl, name, sizeof name);
    std::printf("Engine Data: %s\n", name);
    FMOD::Channel* ch = nullptr;
    CHECK(sys->playDSP(dsp, nullptr, false, &ch));

    // same drive as cesrender's scenario: idle .. top of the pack's sweeps
    ces::Pack pack;
    std::string err;
    if (!ces::ReadPack(data.data(), data.size(), pack, &err)) { std::printf("pack: %s\n", err.c_str()); return 1; }
    const float idle = 0.1f, top = 1.0f; // RPM Ratio: default Idle Ratio .. redline (top of the recording)
    const float dt = 1024.0f / 48000.0f;
    int updates = 0;
    for (float t = 0; t < 24.0f; t += dt, ++updates)
    {
        auto at = [&](float u) { return idle + u * (top - idle); };
        auto lerp = [](float a, float b, float u) { return a + (b - a) * u; };
        float rpm, load;
        if (t < 2) { rpm = at(0); load = 0.05f; }
        else if (t < 8) { rpm = lerp(at(0), at(1), (t - 2) / 6); load = 1; }
        else if (t < 12) { rpm = lerp(at(1), at(0.02f), (t - 8) / 4); load = 0; }
        else if (t < 14) { rpm = at(0.01f); load = 0.05f; }
        else if (t < 17) { rpm = lerp(at(0.01f), at(0.62f), (t - 14) / 3); load = 0.5f; }
        else if (t < 20) { rpm = at(0.62f); load = 1; }
        else { rpm = lerp(at(0.62f), at(0), (t - 20) / 3); load = 0; }
        dsp->setParameterFloat(iRpm, rpm);
        dsp->setParameterFloat(iLoad, load);
        sys->update();
    }
    FMOD_CPU_USAGE cu = {};
    sys->getCPUUsage(&cu);
    std::printf("rendered %d updates to %s, dsp cpu %.2f%%\n", updates, argv[3], cu.dsp);
    dsp->release();
    sys->release();
    return 0;
}
