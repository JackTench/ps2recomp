#include "MiniTest.h"
#include "runtime/ps2_control.h"
#include "runtime/ps2_memory.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <string>
#include <thread>
#include <vector>

#if !defined(_WIN32)
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>
#endif

namespace
{
    constexpr uint16_t kPadBtnCross = 1u << 14;
    constexpr uint16_t kPadBtnStart = 1u << 3;

    bool startsWith(const std::string &text, const std::string &prefix)
    {
        return text.compare(0, prefix.size(), prefix) == 0;
    }

    // Stands in for the EE thread: one vblank per loop, honouring pause like the scheduler.
    struct FakeGame
    {
        explicit FakeGame(ps2_control::Channel &channel)
            : thread([this, &channel]()
                     {
                         uint64_t tick = 0;
                         while (!done.load())
                         {
                             channel.waitWhilePaused();
                             channel.onVBlank(++tick);
                             std::this_thread::sleep_for(std::chrono::microseconds(200));
                         } })
        {
        }
        ~FakeGame()
        {
            done.store(true);
            thread.join();
        }
        std::atomic<bool> done{false};
        std::thread thread;
    };
}

void register_ps2_control_tests()
{
    MiniTest::Case("ControlChannel", [](TestCase &tc)
                   {
        tc.Run("press lasts the given frames and hold lasts until release", [](TestCase &t)
               {
            ps2_control::Channel channel({});
            channel.onVBlank(100);
            t.Equals(channel.execute("press cross+ly=-1 3"), std::string("ok"), "press accepted");
            t.Equals(channel.execute("hold start"), std::string("ok"), "hold accepted");

            uint16_t buttons = 0xFFFFu;
            uint8_t data[32] = {};
            std::memset(data + 4, 0x80, 4);
            channel.applyPad(buttons, data);
            t.Equals(buttons, static_cast<uint16_t>(0xFFFFu & ~(kPadBtnCross | kPadBtnStart)), "cross and start pressed (active low)");
            t.Equals(data[7], static_cast<uint8_t>(1u), "left stick pushed up");

            channel.onVBlank(103);
            buttons = 0xFFFFu;
            std::memset(data + 4, 0x80, 4);
            channel.applyPad(buttons, data);
            t.Equals(buttons, static_cast<uint16_t>(0xFFFFu & ~kPadBtnStart), "press expired, hold remains");
            t.Equals(data[7], static_cast<uint8_t>(0x80u), "stick back to centre");

            t.Equals(channel.execute("release"), std::string("ok"), "release accepted");
            buttons = 0xFFFFu;
            channel.applyPad(buttons, data);
            t.Equals(buttons, static_cast<uint16_t>(0xFFFFu), "nothing held after release");
        });

        tc.Run("step runs the given vblanks and leaves the game paused", [](TestCase &t)
               {
            ps2_control::Channel channel({});
            {
                FakeGame game(channel);
                const std::string paused = channel.execute("pause");
                t.IsTrue(startsWith(paused, "ok vblank="), "pause replies with status: " + paused);
                t.IsTrue(paused.find("paused=1") != std::string::npos, "paused after pause");

                const uint64_t before = std::stoull(paused.substr(std::strlen("ok vblank=")));
                std::this_thread::sleep_for(std::chrono::milliseconds(20));
                const std::string still = channel.execute("status");
                t.Equals(std::stoull(still.substr(std::strlen("ok vblank="))), before, "no vblanks while paused");

                const std::string stepped = channel.execute("step 5");
                t.IsTrue(stepped.find("paused=1") != std::string::npos, "paused again after step: " + stepped);
                t.Equals(std::stoull(stepped.substr(std::strlen("ok vblank="))), before + 5u, "exactly five vblanks ran");

                t.IsTrue(startsWith(channel.execute("resume"), "ok"), "resume accepted");
                const std::string waited = channel.execute("wait 3");
                t.IsTrue(std::stoull(waited.substr(std::strlen("ok vblank="))) >= before + 8u, "game runs after resume");
                channel.shutdown();
            }
        });

        tc.Run("peek and poke read and write guest RAM", [](TestCase &t)
               {
            std::vector<uint8_t> rdram(PS2_RAM_SIZE, 0u);
            ps2_control::Hooks hooks;
            hooks.rdram = rdram.data();
            ps2_control::Channel channel(std::move(hooks));
            t.Equals(channel.execute("poke 0x00100000 deadbeef"), std::string("ok"), "poke accepted");
            t.Equals(rdram[0x100002], static_cast<uint8_t>(0xBEu), "bytes written in order");
            t.Equals(channel.execute("peek 0x20100000 4"), std::string("ok deadbeef"), "uncached alias reads the same RAM");
            t.IsTrue(startsWith(channel.execute("peek 0x01fffffe 4"), "err"), "read past the end refused");
            t.IsTrue(startsWith(channel.execute("poke 0x100000 abc"), "err"), "odd hex refused");
        });

        tc.Run("bad commands get an error reply", [](TestCase &t)
               {
            ps2_control::Channel channel({});
            t.IsTrue(startsWith(channel.execute("jump"), "err unknown command"), "unknown command");
            t.IsTrue(startsWith(channel.execute("press lz=1"), "err"), "unknown input");
            t.IsTrue(startsWith(channel.execute("step 0"), "err"), "zero step");
            t.Equals(channel.execute("ping"), std::string("ok pong"), "ping");
        });

#if !defined(_WIN32)
        tc.Run("commands work over the Unix socket", [](TestCase &t)
               {
            const std::string path = "/tmp/ps2x_control_test_" + std::to_string(::getpid()) + ".sock";
            ps2_control::Channel channel({});
            std::string error;
            t.IsTrue(channel.listen(path, &error), "listen: " + error);

            const int fd = ::socket(AF_UNIX, SOCK_STREAM, 0);
            sockaddr_un address{};
            address.sun_family = AF_UNIX;
            std::strncpy(address.sun_path, path.c_str(), sizeof(address.sun_path) - 1);
            t.Equals(::connect(fd, reinterpret_cast<sockaddr *>(&address), sizeof(address)), 0, "connect");
            const std::string request = "ping\nstatus\n";
            ::send(fd, request.data(), request.size(), 0);
            std::string reply;
            char buffer[256];
            while (std::count(reply.begin(), reply.end(), '\n') < 2)
            {
                const ssize_t got = ::recv(fd, buffer, sizeof(buffer), 0);
                if (got <= 0)
                    break;
                reply.append(buffer, static_cast<size_t>(got));
            }
            ::close(fd);
            channel.shutdown();
            t.IsTrue(startsWith(reply, "ok pong\nok vblank=0 paused=0"), "two replies in order: " + reply);
        });
#endif
    });
}
