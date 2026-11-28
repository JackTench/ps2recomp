#ifndef PS2_CONTROL_H
#define PS2_CONTROL_H

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

// Live control channel for driving a running game from scripts or an agent.
// PS2X_CONTROL=<socket path> makes the runtime listen on a Unix socket for
// newline-terminated text commands; each command gets exactly one reply line,
// "ok[ ...]" or "err <reason>". Input and stepping are timed in guest vblanks, so
// they stay in step with the game while it is paused. Send "help" for the list.
namespace ps2_control
{
    struct Hooks
    {
        uint8_t *rdram = nullptr;            // guest RAM, for peek/poke
        std::function<void()> requestStop;   // quit
    };

    class Channel
    {
    public:
        explicit Channel(Hooks hooks);
        ~Channel();

        Channel(const Channel &) = delete;
        Channel &operator=(const Channel &) = delete;

        // Starts the socket server thread. Returns false (with a reason) when the socket
        // cannot be created or the platform has no Unix sockets.
        bool listen(const std::string &socketPath, std::string *error = nullptr);

        // Stops the server and releases a paused game thread. Safe to call twice.
        void shutdown();

        // Runs one command line and returns its reply (no trailing newline). Commands that
        // wait for the game (pause, step, wait, shot) block the caller until done.
        std::string execute(const std::string &line);

        // Game thread: called at every VBlankStart with the new vblank count.
        void onVBlank(uint64_t tick);

        // Game thread: blocks while the game is paused. Cheap when not paused.
        void waitWhilePaused()
        {
            if (m_pauseGate.load(std::memory_order_relaxed))
                blockWhilePaused();
        }

        // Pad read: applies held and pressed inputs. buttons is active-low as on the
        // pad; data is the 32-byte pad buffer (bytes 4..7 = rx, ry, lx, ly).
        void applyPad(uint16_t &buttons, uint8_t *data) const;

        // Host render thread: takes a pending screenshot request, then reports the result.
        bool takeScreenshotRequest(std::string &path);
        void completeScreenshot(bool ok, uint32_t width, uint32_t height);

    private:
        struct Input
        {
            uint16_t buttons = 0u;
            uint8_t stickMask = 0u;
            uint8_t stick[4] = {0x80, 0x80, 0x80, 0x80};
            uint64_t untilTick = 0u; // exclusive; UINT64_MAX = held until released
        };

        void blockWhilePaused();
        void serve();
        std::string cmdPause();
        std::string cmdStep(uint64_t frames);
        std::string cmdWait(uint64_t frames);
        std::string cmdShot(const std::string &path);
        std::string cmdPeek(uint32_t address, uint32_t length);
        std::string cmdPoke(uint32_t address, const std::string &hex);
        std::string addInput(const std::string &inputs, uint64_t untilTick);
        std::string statusLine();

        Hooks m_hooks;

        mutable std::mutex m_mutex;
        std::condition_variable m_cv;
        std::atomic<bool> m_pauseGate{false};
        bool m_paused = false;
        bool m_blocked = false;     // game thread is parked in blockWhilePaused
        uint64_t m_blockEpoch = 0u; // counts entries into the parked state
        uint64_t m_stepRemaining = 0u;
        bool m_stopping = false;
        std::atomic<uint64_t> m_tick{0u};
        std::vector<Input> m_inputs;

        std::string m_shotPath;
        bool m_shotPending = false;
        bool m_shotDone = false;
        bool m_shotOk = false;
        uint32_t m_shotWidth = 0u;
        uint32_t m_shotHeight = 0u;

        std::string m_socketPath;
        int m_listenFd = -1;
        std::thread m_server;
    };

    // The channel the runtime hooks consult; null when PS2X_CONTROL is not set.
    Channel *active();
    void setActive(Channel *channel);
}

#endif
