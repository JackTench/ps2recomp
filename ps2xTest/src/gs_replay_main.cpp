// ps2x_gs_replay: replays a GS stream capture through the GS frontend and a raster backend on one
// thread, for timing and profiling the GS thread's work without the game.
//
//   PS2X_GS_CAPTURE=<file>,<first vblank>,<vblanks>   (in the game run: writes the capture)
//   ps2x_gs_replay <capture> [reps] [--cpu] [--profile]
//   PS2X_GS_SCALE=<n>: upscaled; PS2X_GS_REPLAY_PPM=<file>: writes the last presented frame
//
// Each run starts from the captured local memory and registers. Prints time per run and a hash of
// local memory at the end; PS2X_GS_VRAMHASH=1 adds the Vulkan backend's hash per present, so two
// builds can be compared present by present.
#include "runtime/gs/gs_frontend.h"
#include "runtime/gs/gs_replay.h"
#include "runtime/gs/gs_vulkan_backend.h"
#include "runtime/ps2_memory.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <execinfo.h>
#include <memory>
#include <pthread.h>
#include <string>
#include <thread>
#include <vector>

// --profile: samples the replaying thread every millisecond (SIGPROF + backtrace through the unwind
// tables) and writes ps2x_profile.txt in the runner's format (work/tools/symprof.py reads it).
namespace
{
    constexpr uint32_t kMaxSamples = 400000;
    constexpr int kDepth = 32;
    void *g_samples[kMaxSamples][kDepth];
    int g_depth[kMaxSamples];
    std::atomic<uint32_t> g_count{0};

    void sample(int, siginfo_t *, void *)
    {
        const uint32_t i = g_count.fetch_add(1);
        if (i < kMaxSamples)
            g_depth[i] = backtrace(g_samples[i], kDepth);
    }

    void writeProfile()
    {
        std::FILE *out = std::fopen("ps2x_profile.txt", "w");
        if (!out)
            return;
        std::fprintf(out, "vblanks 0\n");
        const uint32_t count = std::min(g_count.load(), kMaxSamples);
        for (uint32_t i = 0; i < count; ++i)
        {
            std::fprintf(out, "S");
            // backtrace's own frame and the signal trampoline come first; symprof skips libc frames
            for (int d = 1; d < g_depth[i]; ++d)
                std::fprintf(out, " %p", g_samples[i][d]);
            std::fprintf(out, "\n");
        }
        std::FILE *maps = std::fopen("/proc/self/maps", "r");
        char line[512];
        while (maps && std::fgets(line, sizeof(line), maps))
            std::fprintf(out, "M %s", line);
        if (maps)
            std::fclose(maps);
        std::fclose(out);
        std::fprintf(stderr, "[gs-replay] wrote %u samples to ps2x_profile.txt\n", count);
    }
}

int main(int argc, char **argv)
{
    if (argc < 2)
    {
        std::fprintf(stderr, "usage: ps2x_gs_replay <capture> [reps] [--cpu]\n");
        return 2;
    }
    int reps = 1;
    bool cpu = false, profile = false;
    for (int i = 2; i < argc; ++i)
    {
        if (std::strcmp(argv[i], "--cpu") == 0)
            cpu = true;
        else if (std::strcmp(argv[i], "--profile") == 0)
            profile = true;
        else
            reps = std::max(1, std::atoi(argv[i]));
    }
    static std::vector<uint8_t> vram(4u << 20);
    static GSRegisters regs{};
    static GS gs;
    gs.init(vram.data(), static_cast<uint32_t>(vram.size()), &regs);
    if (!cpu)
    {
        auto backend = std::make_unique<GSVulkanBackend>();
        std::string error;
        if (!backend->Create(error))
        {
            std::fprintf(stderr, "Vulkan backend: %s\n", error.c_str());
            return 1;
        }
        gs.setRasterBackend(std::move(backend));
    }
    std::atomic<bool> done{false};
    std::thread sampler;
    if (profile)
    {
        void *warm[4];
        backtrace(warm, 4); // loads the unwinder outside the signal handler
        struct sigaction action{};
        action.sa_sigaction = sample;
        sigemptyset(&action.sa_mask);
        action.sa_flags = SA_RESTART | SA_SIGINFO;
        sigaction(SIGPROF, &action, nullptr);
        const pthread_t self = pthread_self();
        sampler = std::thread([&, self] {
            while (!done.load())
            {
                pthread_kill(self, SIGPROF);
                std::this_thread::sleep_for(std::chrono::microseconds(1000));
            }
        });
    }
    const int result = ps2gsReplay(gs, argv[1], reps);
    if (profile)
    {
        done = true;
        sampler.join();
        writeProfile();
    }
    // PS2X_GS_REPLAY_PPM=<file>: the last presented frame (upscaled with PS2X_GS_SCALE), as PPM.
    if (const char *ppm = std::getenv("PS2X_GS_REPLAY_PPM"); ppm && *ppm)
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(300)); // the present thread's conversion
        std::vector<uint8_t> pixels;
        uint32_t w = 0, h = 0;
        if (gs.copyLatchedHostPresentationFrame(pixels, w, h, nullptr, nullptr, nullptr) && w && h)
            if (std::FILE *f = std::fopen(ppm, "wb"))
            {
                std::fprintf(f, "P6\n%u %u\n255\n", w, h);
                for (size_t i = 0; i < static_cast<size_t>(w) * h; ++i)
                    std::fwrite(pixels.data() + i * 4u, 1, 3, f);
                std::fclose(f);
                std::fprintf(stderr, "[gs-replay] wrote %ux%u frame to %s\n", w, h, ppm);
            }
    }
    return result;
}
