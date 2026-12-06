// cespack: builds an engine pack (.ces) from recordings.
//   cespack <folder> <cylinders> <out.ces> [name]
// The folder holds ENGINE_ACCEL.wav, ENGINE_DECEL.wav, ENGINE_IDLE.wav and optionally
// EXHAUST_ACCEL.wav, EXHAUST_DECEL.wav, EXHAUST_IDLE.wav: on-load and off-load sweeps across the rev range,
// recorded in motion, plus a steady idle. Any rate, 16/24/32-bit PCM or float, mono or stereo (mixed down).
#include "../src/ces_analysis.h"
#include <cstdio>
#include <cstdlib>

static bool Load(const std::string& path, std::vector<float>& out, bool required)
{
    std::string err;
    if (ces::ReadWavMono(path, out, &err)) { std::printf("read %s (%.2f s)\n", path.c_str(), out.size() / (double)ces::kAnalysisRate); return true; }
    if (required) std::printf("error: %s\n", err.c_str());
    out.clear();
    return !required;
}

int main(int argc, char** argv)
{
    if (argc < 4)
    {
        std::printf("usage: cespack <folder> <cylinders> <out.ces> [name]\n");
        return 2;
    }
    std::string dir = argv[1];
    int cyl = std::atoi(argv[2]);
    if (cyl < 1 || cyl > 16) { std::printf("error: cylinders must be 1..16\n"); return 2; }
    std::string name = argc >= 5 ? argv[4] : dir.substr(dir.find_last_of("/\\") + 1);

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
    ces::Pack pack;
    std::string log;
    bool ok = ces::BuildPack(src, cyl, name, pack, &log);
    std::printf("%s", log.c_str());
    if (!ok) { std::printf("error: analysis failed\n"); return 1; }
    std::vector<uint8_t> bytes = ces::WritePack(pack);
    FILE* f = std::fopen(argv[3], "wb");
    if (!f || std::fwrite(bytes.data(), 1, bytes.size(), f) != bytes.size()) { std::printf("error: cannot write %s\n", argv[3]); if (f) std::fclose(f); return 1; }
    std::fclose(f);
    std::printf("wrote %s (%.1f MB)\n", argv[3], bytes.size() / 1048576.0);
    return 0;
}
