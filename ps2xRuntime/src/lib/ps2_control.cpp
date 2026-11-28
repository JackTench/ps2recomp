#include "runtime/ps2_control.h"
#include "runtime/ps2_pad.h"
#include "runtime/ps2_memory.h"

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <sstream>

#if !defined(_WIN32)
#include <poll.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>
#define PS2X_CONTROL_HAS_SOCKETS 1
#endif

namespace ps2_control
{
    namespace
    {
        std::atomic<Channel *> g_active{nullptr};

        constexpr uint64_t kHeldForever = std::numeric_limits<uint64_t>::max();
        constexpr uint64_t kDefaultPressFrames = 6u;
        constexpr uint32_t kMaxPeekBytes = 4096u;
        constexpr auto kPauseTimeout = std::chrono::seconds(10);
        constexpr auto kFrameWaitTimeout = std::chrono::seconds(120);
        constexpr auto kShotTimeout = std::chrono::seconds(10);

        const char kHelp[] =
            "ok commands: ping | status | pause | resume | step [frames=1] | wait <frames> | "
            "press <inputs> [frames=6] | hold <inputs> | release | shot <path.png> | "
            "peek <addr> [len=16] | poke <addr> <hexbytes> | quit. "
            "inputs: button names (cross circle square triangle up down left right l1 r1 l2 r2 l3 r3 start select) "
            "and lx= ly= rx= ry= from -1 to 1, joined with '+', e.g. press cross+ly=-1 30";

        bool parseUnsigned(const std::string &text, uint64_t &out)
        {
            if (text.empty())
                return false;
            char *end = nullptr;
            const unsigned long long value = std::strtoull(text.c_str(), &end, 0);
            if (!end || *end != '\0')
                return false;
            out = value;
            return true;
        }

        bool physicalRange(uint32_t address, uint32_t length, uint32_t &physical)
        {
            physical = address & 0x1FFFFFFFu;
            return length <= PS2_RAM_SIZE && physical <= PS2_RAM_SIZE - length;
        }
    }

    Channel *active()
    {
        return g_active.load(std::memory_order_acquire);
    }

    void setActive(Channel *channel)
    {
        g_active.store(channel, std::memory_order_release);
    }

    Channel::Channel(Hooks hooks)
        : m_hooks(std::move(hooks))
    {
    }

    Channel::~Channel()
    {
        shutdown();
    }

    bool Channel::listen(const std::string &socketPath, std::string *error)
    {
#if defined(PS2X_CONTROL_HAS_SOCKETS)
        sockaddr_un address{};
        if (socketPath.empty() || socketPath.size() >= sizeof(address.sun_path))
        {
            if (error)
                *error = "socket path is empty or too long";
            return false;
        }
        const int fd = ::socket(AF_UNIX, SOCK_STREAM, 0);
        if (fd < 0)
        {
            if (error)
                *error = std::string("socket: ") + std::strerror(errno);
            return false;
        }
        address.sun_family = AF_UNIX;
        std::memcpy(address.sun_path, socketPath.c_str(), socketPath.size() + 1);
        ::unlink(socketPath.c_str());
        if (::bind(fd, reinterpret_cast<sockaddr *>(&address), sizeof(address)) != 0 || ::listen(fd, 4) != 0)
        {
            if (error)
                *error = std::string("bind/listen: ") + std::strerror(errno);
            ::close(fd);
            return false;
        }
        m_listenFd = fd;
        m_socketPath = socketPath;
        m_server = std::thread([this]()
                               { serve(); });
        return true;
#else
        (void)socketPath;
        if (error)
            *error = "control sockets are not supported on this platform";
        return false;
#endif
    }

    void Channel::shutdown()
    {
        {
            std::lock_guard lock(m_mutex);
            m_stopping = true;
            m_paused = false;
            m_stepRemaining = 0u;
            m_pauseGate.store(false, std::memory_order_relaxed);
        }
        m_cv.notify_all();
        if (m_server.joinable())
            m_server.join();
#if defined(PS2X_CONTROL_HAS_SOCKETS)
        if (m_listenFd >= 0)
        {
            ::close(m_listenFd);
            m_listenFd = -1;
            ::unlink(m_socketPath.c_str());
        }
#endif
    }

    void Channel::serve()
    {
#if defined(PS2X_CONTROL_HAS_SOCKETS)
        auto stopping = [this]()
        {
            std::lock_guard lock(m_mutex);
            return m_stopping;
        };
        while (!stopping())
        {
            pollfd listenPoll{m_listenFd, POLLIN, 0};
            if (::poll(&listenPoll, 1, 200) <= 0)
                continue;
            const int client = ::accept(m_listenFd, nullptr, nullptr);
            if (client < 0)
                continue;
            std::string pending;
            char buffer[1024];
            bool open = true;
            while (open && !stopping())
            {
                pollfd clientPoll{client, POLLIN, 0};
                if (::poll(&clientPoll, 1, 200) <= 0)
                    continue;
                const ssize_t received = ::recv(client, buffer, sizeof(buffer), 0);
                if (received <= 0)
                    break;
                pending.append(buffer, static_cast<size_t>(received));
                size_t newline;
                while ((newline = pending.find('\n')) != std::string::npos)
                {
                    std::string line = pending.substr(0, newline);
                    pending.erase(0, newline + 1);
                    const std::string reply = execute(line) + "\n";
                    if (::send(client, reply.data(), reply.size(), MSG_NOSIGNAL) < 0)
                    {
                        open = false;
                        break;
                    }
                }
            }
            ::close(client);
        }
#endif
    }

    std::string Channel::execute(const std::string &rawLine)
    {
        std::string line = rawLine;
        while (!line.empty() && (line.back() == '\r' || line.back() == ' '))
            line.pop_back();
        std::istringstream words(line);
        std::string command;
        words >> command;
        std::vector<std::string> args;
        for (std::string word; words >> word;)
            args.push_back(word);

        auto frameArg = [&](size_t index, uint64_t fallback, uint64_t &out) -> bool
        {
            if (index >= args.size())
            {
                out = fallback;
                return true;
            }
            return parseUnsigned(args[index], out);
        };

        if (command.empty())
            return "err empty command";
        if (command == "help")
            return kHelp;
        if (command == "ping")
            return "ok pong";
        if (command == "status")
            return statusLine();
        if (command == "pause")
            return cmdPause();
        if (command == "resume")
        {
            {
                std::lock_guard lock(m_mutex);
                m_paused = false;
                m_stepRemaining = 0u;
                m_pauseGate.store(false, std::memory_order_relaxed);
            }
            m_cv.notify_all();
            return statusLine();
        }
        if (command == "step")
        {
            uint64_t frames = 0u;
            if (!frameArg(0, 1u, frames) || frames == 0u)
                return "err usage: step [frames>0]";
            return cmdStep(frames);
        }
        if (command == "wait")
        {
            uint64_t frames = 0u;
            if (args.size() != 1u || !parseUnsigned(args[0], frames) || frames == 0u)
                return "err usage: wait <frames>";
            return cmdWait(frames);
        }
        if (command == "press")
        {
            uint64_t frames = 0u;
            if (args.empty() || args.size() > 2u || !frameArg(1, kDefaultPressFrames, frames) || frames == 0u)
                return "err usage: press <inputs> [frames]";
            return addInput(args[0], m_tick.load(std::memory_order_acquire) + frames);
        }
        if (command == "hold")
        {
            if (args.size() != 1u)
                return "err usage: hold <inputs>";
            return addInput(args[0], kHeldForever);
        }
        if (command == "release")
        {
            std::lock_guard lock(m_mutex);
            m_inputs.clear();
            return "ok";
        }
        if (command == "shot")
        {
            if (args.size() != 1u)
                return "err usage: shot <path.png>";
            return cmdShot(args[0]);
        }
        if (command == "peek")
        {
            uint64_t address = 0u, length = 0u;
            if (args.empty() || args.size() > 2u || !parseUnsigned(args[0], address) || !frameArg(1, 16u, length) ||
                length == 0u || length > kMaxPeekBytes)
                return "err usage: peek <addr> [len 1..4096]";
            return cmdPeek(static_cast<uint32_t>(address), static_cast<uint32_t>(length));
        }
        if (command == "poke")
        {
            uint64_t address = 0u;
            if (args.size() != 2u || !parseUnsigned(args[0], address))
                return "err usage: poke <addr> <hexbytes>";
            return cmdPoke(static_cast<uint32_t>(address), args[1]);
        }
        if (command == "quit")
        {
            if (m_hooks.requestStop)
                m_hooks.requestStop();
            return "ok";
        }
        return "err unknown command '" + command + "' (try help)";
    }

    std::string Channel::statusLine()
    {
        std::lock_guard lock(m_mutex);
        uint16_t buttons = 0u;
        for (const Input &input : m_inputs)
            buttons |= input.buttons;
        char text[128];
        std::snprintf(text, sizeof(text), "ok vblank=%llu paused=%d inputs=%zu buttons=0x%04x",
                      static_cast<unsigned long long>(m_tick.load(std::memory_order_acquire)),
                      (m_paused && m_stepRemaining == 0u) ? 1 : 0, m_inputs.size(), buttons);
        return text;
    }

    std::string Channel::cmdPause()
    {
        {
            std::unique_lock lock(m_mutex);
            m_paused = true;
            m_stepRemaining = 0u;
            m_pauseGate.store(true, std::memory_order_relaxed);
            if (!m_cv.wait_for(lock, kPauseTimeout, [this]()
                               { return m_blocked || m_stopping; }))
            {
                return "err game thread did not reach a pause point";
            }
        }
        return statusLine();
    }

    std::string Channel::cmdStep(uint64_t frames)
    {
        {
            std::unique_lock lock(m_mutex);
            const uint64_t epoch = m_blockEpoch;
            m_stepRemaining = frames;
            m_paused = true; // re-armed once the frames have run
            m_pauseGate.store(false, std::memory_order_relaxed);
            m_cv.notify_all();
            if (!m_cv.wait_for(lock, kFrameWaitTimeout, [this, epoch]()
                               { return (m_stepRemaining == 0u && m_blocked && m_blockEpoch != epoch) || m_stopping; }))
            {
                return "err step timed out";
            }
        }
        return statusLine();
    }

    std::string Channel::cmdWait(uint64_t frames)
    {
        {
            std::unique_lock lock(m_mutex);
            if (m_paused)
                return "err paused (use step)";
            const uint64_t target = m_tick.load(std::memory_order_acquire) + frames;
            if (!m_cv.wait_for(lock, kFrameWaitTimeout, [this, target]()
                               { return m_tick.load(std::memory_order_acquire) >= target || m_paused || m_stopping; }))
            {
                return "err wait timed out";
            }
        }
        return statusLine();
    }

    std::string Channel::cmdShot(const std::string &path)
    {
        std::unique_lock lock(m_mutex);
        if (m_shotPending)
            return "err a screenshot is already pending";
        m_shotPath = path;
        m_shotPending = true;
        m_shotDone = false;
        if (!m_cv.wait_for(lock, kShotTimeout, [this]()
                           { return m_shotDone || m_stopping; }))
        {
            m_shotPending = false;
            return "err screenshot timed out";
        }
        if (!m_shotDone)
            return "err stopping";
        char text[64];
        std::snprintf(text, sizeof(text), " %ux%u", m_shotWidth, m_shotHeight);
        return m_shotOk ? "ok " + path + text : "err could not write " + path;
    }

    std::string Channel::cmdPeek(uint32_t address, uint32_t length)
    {
        uint32_t physical = 0u;
        if (!m_hooks.rdram || !physicalRange(address, length, physical))
            return "err address out of RAM";
        std::string reply = "ok ";
        reply.reserve(3u + length * 2u);
        static const char kHex[] = "0123456789abcdef";
        for (uint32_t i = 0; i < length; ++i)
        {
            const uint8_t byte = m_hooks.rdram[physical + i];
            reply.push_back(kHex[byte >> 4]);
            reply.push_back(kHex[byte & 0xF]);
        }
        return reply;
    }

    std::string Channel::cmdPoke(uint32_t address, const std::string &hex)
    {
        if (hex.empty() || (hex.size() & 1u) != 0u)
            return "err hexbytes must be an even number of hex digits";
        std::vector<uint8_t> bytes;
        for (size_t i = 0; i < hex.size(); i += 2)
        {
            char pair[3] = {hex[i], hex[i + 1], '\0'};
            char *end = nullptr;
            const unsigned long value = std::strtoul(pair, &end, 16);
            if (!end || *end != '\0')
                return "err bad hex digit";
            bytes.push_back(static_cast<uint8_t>(value));
        }
        uint32_t physical = 0u;
        if (!m_hooks.rdram || !physicalRange(address, static_cast<uint32_t>(bytes.size()), physical))
            return "err address out of RAM";
        std::memcpy(m_hooks.rdram + physical, bytes.data(), bytes.size());
        return "ok";
    }

    std::string Channel::addInput(const std::string &inputs, uint64_t untilTick)
    {
        std::ostringstream errors;
        const std::vector<ps2_pad_script::Entry> parsed = ps2_pad_script::parse("0:" + inputs, &errors);
        if (!errors.str().empty() || parsed.size() != 1u)
            return "err unknown input in '" + inputs + "'";
        Input input;
        input.buttons = parsed[0].buttons;
        input.stickMask = parsed[0].stickMask;
        std::memcpy(input.stick, parsed[0].stick, sizeof(input.stick));
        input.untilTick = untilTick;
        std::lock_guard lock(m_mutex);
        m_inputs.push_back(input);
        return "ok";
    }

    void Channel::onVBlank(uint64_t tick)
    {
        {
            std::lock_guard lock(m_mutex);
            m_tick.store(tick, std::memory_order_release);
            m_inputs.erase(std::remove_if(m_inputs.begin(), m_inputs.end(), [tick](const Input &input)
                                          { return input.untilTick <= tick; }),
                           m_inputs.end());
            if (m_stepRemaining > 0u && --m_stepRemaining == 0u && m_paused && !m_stopping)
                m_pauseGate.store(true, std::memory_order_relaxed);
        }
        m_cv.notify_all();
    }

    void Channel::blockWhilePaused()
    {
        std::unique_lock lock(m_mutex);
        if (!m_paused || m_stepRemaining != 0u || m_stopping)
            return;
        m_blocked = true;
        ++m_blockEpoch;
        m_cv.notify_all();
        m_cv.wait(lock, [this]()
                  { return !m_paused || m_stepRemaining != 0u || m_stopping; });
        m_blocked = false;
    }

    void Channel::applyPad(uint16_t &buttons, uint8_t *data) const
    {
        static constexpr int kStickByte[4] = {6, 7, 4, 5}; // lx, ly, rx, ry
        std::lock_guard lock(m_mutex);
        for (const Input &input : m_inputs)
        {
            buttons &= static_cast<uint16_t>(~input.buttons);
            for (int axis = 0; axis < 4; ++axis)
            {
                if (input.stickMask & (1u << axis))
                    data[kStickByte[axis]] = input.stick[axis];
            }
        }
    }

    bool Channel::takeScreenshotRequest(std::string &path)
    {
        std::lock_guard lock(m_mutex);
        if (!m_shotPending || m_shotDone)
            return false;
        path = m_shotPath;
        return true;
    }

    void Channel::completeScreenshot(bool ok, uint32_t width, uint32_t height)
    {
        {
            std::lock_guard lock(m_mutex);
            m_shotOk = ok;
            m_shotWidth = width;
            m_shotHeight = height;
            m_shotDone = true;
            m_shotPending = false;
        }
        m_cv.notify_all();
    }
}
