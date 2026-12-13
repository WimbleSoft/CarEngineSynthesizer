// cespack: builds an engine pack (.ces) from recordings.
//   cespack <folder> <cylinders> <out.ces> [name]
// The folder holds ENGINE_ACCEL.wav, ENGINE_DECEL.wav, ENGINE_IDLE.wav and optionally
// EXHAUST_ACCEL.wav, EXHAUST_DECEL.wav, EXHAUST_IDLE.wav: on-load and off-load sweeps across the rev range,
// recorded in motion, plus a steady idle. Any rate, 16/24/32-bit PCM or float, mono or stereo (mixed down).
#include "../src/ces_analysis.h"
#include <cstdio>
#include <cstdlib>
#include <cstring>

static bool Load(const std::string& path, std::vector<float>& out, bool required)
{
    std::string err;
    if (ces::ReadWavMono(path, out, &err)) { std::printf("read %s (%.2f s)\n", path.c_str(), out.size() / (double)ces::kAnalysisRate); return true; }
    if (required) std::printf("error: %s\n", err.c_str());
    out.clear();
    return !required;
}

// "seconds Hz" per line (firing frequency in the WAV's own time), at least two points
static bool ReadTrack(const std::string& path, std::vector<std::pair<float, float>>& out)
{
    FILE* f = std::fopen(path.c_str(), "r");
    if (!f) return false;
    float t, hz;
    while (std::fscanf(f, "%f %f", &t, &hz) == 2) out.push_back({ t, hz });
    std::fclose(f);
    return out.size() >= 2;
}

int main(int argc, char** argv)
{
    if (argc < 4)
    {
        std::printf("usage: cespack <folder> <cylinders> <out.ces> [name] [idle=<rpm>] [sweep=<low>:<high>] [track=<acc.txt>:<dec.txt>]\n"
                    "idle=<rpm>: idle speed, for recordings without an idle take whose sweeps start below idle (in gear)\n"
                    "track=<acc.txt>:<dec.txt>: measured speed curves, one \"seconds firing-Hz\" point per line in each sweep WAV's own time;\n"
                    "  the grain grid follows them (no pitch tracking, quiet ends kept). For sweeps the tracker loses.\n"
                    "sweep=<low>:<high>: the sweeps are linear in rpm over their whole length (made or rendered sweeps),\n"
                    "  ACCEL low -> high and DECEL high -> low; the grain grid follows that line instead of a pitch track\n");
        return 2;
    }
    std::string dir = argv[1];
    int cyl = std::atoi(argv[2]);
    if (cyl < 1 || cyl > 16) { std::printf("error: cylinders must be 1..16\n"); return 2; }
    std::string name = dir.substr(dir.find_last_of("/\\") + 1);
    float idleRpm = 0, sweepLo = 0, sweepHi = 0;
    std::vector<std::pair<float, float>> accTrack, decTrack;
    for (int i = 4; i < argc; ++i)
        if (!std::strncmp(argv[i], "idle=", 5)) idleRpm = (float)std::atof(argv[i] + 5);
        else if (!std::strncmp(argv[i], "track=", 6))
        {
            std::string a = argv[i] + 6; size_t c = a.find(':', 2); // allow a drive letter in the first path
            if (c == std::string::npos || !ReadTrack(a.substr(0, c), accTrack) || !ReadTrack(a.substr(c + 1), decTrack)) { std::printf("error: track=<acc.txt>:<dec.txt> (lines: seconds Hz)\n"); return 2; }
        }
        else if (!std::strncmp(argv[i], "sweep=", 6))
        {
            if (std::sscanf(argv[i] + 6, "%f:%f", &sweepLo, &sweepHi) != 2 || !(sweepLo > 0) || !(sweepHi > sweepLo)) { std::printf("error: sweep=<low>:<high> rpm\n"); return 2; }
        }
        else name = argv[i];

    ces::PackSources src;
    const char* layer[2] = { "ENGINE", "EXHAUST" };
    for (int i = 0; i < 2; ++i)
    {
        std::string base = dir + "/" + layer[i];
        bool req = i == 0;
        if (!Load(base + "_ACCEL.wav", src.acc[i], req) || !Load(base + "_DECEL.wav", src.dec[i], req)) return 1;
        Load(base + "_IDLE.wav", src.idle[i], false);
        if (i == 1 && (src.acc[1].empty() != src.dec[1].empty())) { std::printf("error: exhaust needs both ACCEL and DECEL\n"); return 1; }
    }
    src.sweepLoRpm = sweepLo; src.sweepHiRpm = sweepHi; src.accTrack = accTrack; src.decTrack = decTrack;
    ces::Pack pack;
    std::string log;
    bool ok = ces::BuildPack(src, cyl, name, pack, &log);
    std::printf("%s", log.c_str());
    if (!ok) { std::printf("error: analysis failed\n"); return 1; }
    if (idleRpm > 0)
    {
        const float f = idleRpm * (float)cyl / 120.0f;
        if (f < pack.fLo || f > 0.5f * (pack.fLo + pack.fHi)) { std::printf("error: idle=%.0f rpm is outside the lower half of the sweeps\n", idleRpm); return 1; }
        pack.fIdle = f;
        std::printf("idle set to %.0f rpm (%.1f Hz firing)\n", idleRpm, f);
    }
    std::vector<uint8_t> bytes = ces::WritePack(pack);
    FILE* f = std::fopen(argv[3], "wb");
    if (!f || std::fwrite(bytes.data(), 1, bytes.size(), f) != bytes.size()) { std::printf("error: cannot write %s\n", argv[3]); if (f) std::fclose(f); return 1; }
    std::fclose(f);
    std::printf("wrote %s (%.1f MB)\n", argv[3], bytes.size() / 1048576.0);
    return 0;
}
