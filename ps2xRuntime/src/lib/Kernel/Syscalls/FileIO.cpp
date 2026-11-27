#include "Common.h"
#include "FileIO.h"
#include <cstring>
#include <algorithm>
#include <mutex>
#include <unordered_map>
#include <filesystem>

namespace ps2_syscalls
{
    static PS2VfsMounts currentVfsMounts()
    {
        const PS2Runtime::IoPaths &paths = PS2Runtime::getIoPaths();
        return {paths.hostRoot, paths.cdRoot, paths.mcRoot};
    }

    struct VagAccumEntry
    {
        std::vector<uint8_t> data;
        uint32_t firstBufAddr = 0;
    };
    static std::unordered_map<int, VagAccumEntry> g_vagAccum;
    static std::mutex g_vagAccumMutex;
    static constexpr size_t kVagAccumMaxBytes = 16 * 1024 * 1024;

    void fioOpen(uint8_t *rdram, R5900Context *ctx, PS2Runtime *runtime)
    {
        uint32_t pathAddr = getRegU32(ctx, 4); // $a0
        int flags = (int)getRegU32(ctx, 5);    // $a1 (PS2 FIO flags)

        const char *ps2Path = reinterpret_cast<const char *>(getConstMemPtr(rdram, pathAddr));
        if (!ps2Path)
        {
            std::cerr << "fioOpen error: Invalid path address" << std::endl;
            setReturnS32(ctx, -1);
            return;
        }

        if (!runtime)
        {
            setReturnS32(ctx, -1);
            return;
        }

        const int32_t descriptor = runtime->vfs().open(ps2Path, static_cast<uint32_t>(flags), currentVfsMounts(), runtime->romDevice());
        setReturnS32(ctx, descriptor);
    }

    void fioClose(uint8_t *rdram, R5900Context *ctx, PS2Runtime *runtime)
    {
        int ps2Fd = (int)getRegU32(ctx, 4);

        if (!runtime)
        {
            setReturnS32(ctx, -1);
            return;
        }

        const int32_t ret = runtime->vfs().close(ps2Fd);
        if (ret < 0)
        {
            setReturnS32(ctx, -1);
            return;
        }

        {
            std::lock_guard<std::mutex> lock(g_vagAccumMutex);
            auto it = g_vagAccum.find(ps2Fd);
            if (it != g_vagAccum.end())
            {
                VagAccumEntry &e = it->second;
                if (e.data.size() >= 48)
                {
                    const uint32_t magic = (static_cast<uint32_t>(e.data[0]) << 24) |
                                           (static_cast<uint32_t>(e.data[1]) << 16) |
                                           (static_cast<uint32_t>(e.data[2]) << 8) |
                                           static_cast<uint32_t>(e.data[3]);
                    const uint32_t magicLE = (static_cast<uint32_t>(e.data[3]) << 24) |
                                             (static_cast<uint32_t>(e.data[2]) << 16) |
                                             (static_cast<uint32_t>(e.data[1]) << 8) |
                                             static_cast<uint32_t>(e.data[0]);
                    if (magic == 0x56414770u || magicLE == 0x56414770u)
                    {
                        if (runtime)
                            runtime->audioBackend().onVagTransferFromBuffer(
                                e.data.data(), static_cast<uint32_t>(e.data.size()),
                                e.firstBufAddr ? e.firstBufAddr : 0u);
                    }
                }
                g_vagAccum.erase(it);
            }
        }

        setReturnS32(ctx, 0);
    }

    void fioRead(uint8_t *rdram, R5900Context *ctx, PS2Runtime *runtime)
    {
        int ps2Fd = (int)getRegU32(ctx, 4);   // $a0
        uint32_t bufAddr = getRegU32(ctx, 5); // $a1
        size_t size = getRegU32(ctx, 6);      // $a2

        uint8_t *hostBuf = getMemPtr(rdram, bufAddr);
        if (!hostBuf)
        {
            std::cerr << "fioRead error: Invalid buffer address for fd " << ps2Fd << std::endl;
            setReturnS32(ctx, -1); // -EFAULT
            return;
        }
        if (!runtime)
        {
            std::cerr << "fioRead error: Invalid file descriptor " << ps2Fd << std::endl;
            setReturnS32(ctx, -1); // -EBADF
            return;
        }
        if (size == 0)
        {
            setReturnS32(ctx, 0); // Read 0 bytes
            return;
        }

        const int64_t readResult = runtime->vfs().read(ps2Fd, hostBuf, size);
        if (readResult < 0)
        {
            setReturnS32(ctx, -1);
            return;
        }
        const size_t bytesRead = static_cast<size_t>(readResult);
        if (bytesRead > 0)
        {
            ps2TraceGuestRangeWrite(rdram, bufAddr, static_cast<uint32_t>(bytesRead), "fioRead", ctx);
        }

        {
            std::lock_guard<std::mutex> lock(g_vagAccumMutex);
            auto it = g_vagAccum.find(ps2Fd);
            if (it != g_vagAccum.end())
            {
                VagAccumEntry &e = it->second;
                if (e.data.size() + bytesRead <= kVagAccumMaxBytes)
                    e.data.insert(e.data.end(), hostBuf, hostBuf + bytesRead);
            }
            else if (bytesRead >= 4)
            {
                const uint32_t magic = (static_cast<uint32_t>(hostBuf[0]) << 24) |
                                       (static_cast<uint32_t>(hostBuf[1]) << 16) |
                                       (static_cast<uint32_t>(hostBuf[2]) << 8) |
                                       static_cast<uint32_t>(hostBuf[3]);
                const uint32_t magicLE = (static_cast<uint32_t>(hostBuf[3]) << 24) |
                                         (static_cast<uint32_t>(hostBuf[2]) << 16) |
                                         (static_cast<uint32_t>(hostBuf[1]) << 8) |
                                         static_cast<uint32_t>(hostBuf[0]);
                if (magic == 0x56414770u || magicLE == 0x56414770u)
                {
                    VagAccumEntry &e = g_vagAccum[ps2Fd];
                    e.firstBufAddr = bufAddr;
                    if (bytesRead <= kVagAccumMaxBytes)
                        e.data.assign(hostBuf, hostBuf + bytesRead);
                }
            }
        }

        setReturnS32(ctx, (int32_t)bytesRead);
    }

    void fioWrite(uint8_t *rdram, R5900Context *ctx, PS2Runtime *runtime)
    {
        int ps2Fd = (int)getRegU32(ctx, 4);   // $a0
        uint32_t bufAddr = getRegU32(ctx, 5); // $a1
        size_t size = getRegU32(ctx, 6);      // $a2

        const uint8_t *hostBuf = getConstMemPtr(rdram, bufAddr);
        if (!hostBuf)
        {
            setReturnS32(ctx, -1);
            return;
        }

        if (!runtime)
        {
            setReturnS32(ctx, -1); // -EFAULT
            return;
        }

        if (size == 0)
        {
            setReturnS32(ctx, 0); // Wrote 0 bytes
            return;
        }

        const int64_t writeResult = runtime->vfs().write(ps2Fd, hostBuf, size);
        if (writeResult < 0)
        {
            setReturnS32(ctx, -1);
            return;
        }

        // returns number of bytes written
        setReturnS32(ctx, static_cast<int32_t>(writeResult));
    }

    void fioLseek(uint8_t *rdram, R5900Context *ctx, PS2Runtime *runtime)
    {
        int ps2Fd = (int)getRegU32(ctx, 4);  // $a0
        int32_t offset = getRegU32(ctx, 5);  // $a1 (PS2 seems to use 32-bit offset here commonly)
        int whence = (int)getRegU32(ctx, 6); // $a2 (PS2 FIO_SEEK constants)

        if (!runtime)
        {
            std::cerr << "fioLseek error: Invalid file descriptor " << ps2Fd << std::endl;
            setReturnS32(ctx, -1); // -EBADF
            return;
        }

        int hostWhence;
        switch (whence)
        {
        case PS2_FIO_SEEK_SET:
            hostWhence = SEEK_SET;
            break;
        case PS2_FIO_SEEK_CUR:
            hostWhence = SEEK_CUR;
            break;
        case PS2_FIO_SEEK_END:
            hostWhence = SEEK_END;
            break;
        default:
            std::cerr << "fioLseek error: Invalid whence value " << whence << " for fd " << ps2Fd << std::endl;
            setReturnS32(ctx, -1); // -EINVAL
            return;
        }

        const int64_t newPos = runtime->vfs().seek(ps2Fd, offset, hostWhence);
        if (newPos < 0)
        {
            setReturnS32(ctx, -1);
        }
        else
        {
            if (static_cast<uint64_t>(newPos) > 0x7FFFFFFFu)
            {
                std::cerr << "fioLseek warning: New position exceeds 32-bit for fd " << ps2Fd << std::endl;
                setReturnS32(ctx, -1);
            }
            else
            {
                setReturnS32(ctx, (int32_t)newPos);
            }
        }
    }

    void fioMkdir(uint8_t *rdram, R5900Context *ctx, PS2Runtime *runtime)
    {
        uint32_t pathAddr = getRegU32(ctx, 4); // $a0
        // int mode = (int)getRegU32(ctx, 5);  // $a1 - ignored on host

        const char *ps2Path = reinterpret_cast<const char *>(getConstMemPtr(rdram, pathAddr));
        if (!ps2Path)
        {
            std::cerr << "fioMkdir error: Invalid path address" << std::endl;
            setReturnS32(ctx, -1); // -EFAULT
            return;
        }
        std::filesystem::path hostPath;
        if (!runtime || !runtime->vfs().resolveHostPath(ps2Path, currentVfsMounts(), hostPath))
        {
            std::cerr << "fioMkdir error: Failed to translate path '" << ps2Path << "'" << std::endl;
            setReturnS32(ctx, -1);
            return;
        }
        std::error_code ec;
        bool success = std::filesystem::create_directory(hostPath, ec);

        if (!success && ec)
        {
            std::cerr << "fioMkdir error: create_directory failed for '" << hostPath.string()
                      << "': " << ec.message() << std::endl;
            setReturnS32(ctx, -1);
        }
        else
        {
            RUNTIME_LOG("fioMkdir: Created directory '" << hostPath.string() << "'");
            setReturnS32(ctx, 0); // Success
        }
    }

    void fioChdir(uint8_t *rdram, R5900Context *ctx, PS2Runtime *runtime)
    {
        uint32_t pathAddr = getRegU32(ctx, 4); // $a0
        const char *ps2Path = reinterpret_cast<const char *>(getConstMemPtr(rdram, pathAddr));
        if (!ps2Path)
        {
            std::cerr << "fioChdir error: Invalid path address" << std::endl;
            setReturnS32(ctx, -1);
            return;
        }

        PS2VfsStat status;
        if (!runtime || !runtime->vfs().stat(ps2Path, currentVfsMounts(), runtime->romDevice(), status) || !status.directory)
        {
            setReturnS32(ctx, -1);
        }
        else
        {
            setReturnS32(ctx, 0);
        }
    }

    void fioRmdir(uint8_t *rdram, R5900Context *ctx, PS2Runtime *runtime)
    {
        uint32_t pathAddr = getRegU32(ctx, 4); // $a0
        const char *ps2Path = reinterpret_cast<const char *>(getConstMemPtr(rdram, pathAddr));
        if (!ps2Path)
        {
            std::cerr << "fioRmdir error: Invalid path address" << std::endl;
            setReturnS32(ctx, -1);
            return;
        }
        std::filesystem::path hostPath;
        if (!runtime || !runtime->vfs().resolveHostPath(ps2Path, currentVfsMounts(), hostPath))
        {
            std::cerr << "fioRmdir error: Failed to translate path '" << ps2Path << "'" << std::endl;
            setReturnS32(ctx, -1);
            return;
        }

        std::error_code ec;
        bool success = std::filesystem::remove(hostPath, ec);

        if (!success || ec)
        {
            std::cerr << "fioRmdir error: remove failed for '" << hostPath.string() << "': " << ec.message() << std::endl;
            setReturnS32(ctx, -1);
        }
        else
        {
            RUNTIME_LOG("fioRmdir: Removed directory '" << hostPath.string() << "'");
            setReturnS32(ctx, 0); // Success
        }
    }

    void fioGetstat(uint8_t *rdram, R5900Context *ctx, PS2Runtime *runtime)
    {
        uint32_t pathAddr = getRegU32(ctx, 4);    // $a0
        uint32_t statBufAddr = getRegU32(ctx, 5); // $a1

        const char *ps2Path = reinterpret_cast<const char *>(getConstMemPtr(rdram, pathAddr));
        uint8_t *ps2StatBuf = getMemPtr(rdram, statBufAddr);

        if (!ps2Path)
        {
            std::cerr << "fioGetstat error: Invalid path addr" << std::endl;
            setReturnS32(ctx, -1);
            return;
        }
        if (!ps2StatBuf)
        {
            std::cerr << "fioGetstat error: Invalid buffer addr" << std::endl;
            setReturnS32(ctx, -1);
            return;
        }

        if (!runtime)
        {
            setReturnS32(ctx, -1);
            return;
        }

        PS2VfsStat status;
        if (!runtime->vfs().stat(ps2Path, currentVfsMounts(), runtime->romDevice(), status))
        {
            setReturnS32(ctx, -1);
            return;
        }

        io_stat_t guest{};
        guest.mode = (status.directory ? kFioSoIfDir : kFioSoIfReg) | kFioSoIROth | kFioSoIXOth | (status.readOnly ? 0u : kFioSoIWOth);
        guest.size = static_cast<uint32_t>(status.size & 0xFFFFFFFFu);
        guest.hisize = static_cast<uint32_t>(status.size >> 32u);
        encodePs2Time(status.created, guest.ctime);
        encodePs2Time(status.accessed, guest.atime);
        encodePs2Time(status.modified, guest.mtime);
        std::memcpy(ps2StatBuf, &guest, sizeof(guest));
        ps2TraceGuestRangeWrite(rdram, statBufAddr, sizeof(guest), "fioGetstat", ctx);
        setReturnS32(ctx, 0);
    }

    void fioRemove(uint8_t *rdram, R5900Context *ctx, PS2Runtime *runtime)
    {
        uint32_t pathAddr = getRegU32(ctx, 4); // $a0
        const char *ps2Path = reinterpret_cast<const char *>(getConstMemPtr(rdram, pathAddr));
        if (!ps2Path)
        {
            std::cerr << "fioRemove error: Invalid path" << std::endl;
            setReturnS32(ctx, -1);
            return;
        }

        std::filesystem::path hostPath;
        if (!runtime || !runtime->vfs().resolveHostPath(ps2Path, currentVfsMounts(), hostPath))
        {
            std::cerr << "fioRemove error: Path translate fail" << std::endl;
            setReturnS32(ctx, -1);
            return;
        }

        std::error_code ec;
        bool success = std::filesystem::remove(hostPath, ec);

        if (!success || ec)
        {
            std::cerr << "fioRemove error: remove failed for '" << hostPath.string() << "': " << ec.message() << std::endl;
            setReturnS32(ctx, -1);
        }
        else
        {
            RUNTIME_LOG("fioRemove: Removed file '" << hostPath.string() << "'");
            setReturnS32(ctx, 0); // Success
        }
    }

    // Directory listing (sceDopen/sceDread/sceDclose). The SDK versions talk to the
    // IOP FILEIO server, which the BIOS-free runtime never binds, so list the host
    // directory the guest path resolves to instead.
    namespace
    {
        struct GuestDirEntry
        {
            std::string name;
            bool directory = false;
            uint64_t size = 0;
        };
        struct GuestDirHandle
        {
            std::vector<GuestDirEntry> entries;
            size_t next = 0;
            bool isoNames = false; // cdrom: report ISO 9660 file names with their ";1" version
        };
        constexpr int32_t kDirHandleBase = 64; // keep clear of VFS file descriptors
        constexpr uint32_t kSceDirentNameOffset = 64u; // after struct sce_stat
        constexpr uint32_t kSceDirentNameSize = 256u;
        constexpr uint32_t kSceDirentSize = kSceDirentNameOffset + kSceDirentNameSize + 4u;
        std::mutex g_dirMutex;
        std::unordered_map<int32_t, GuestDirHandle> g_dirHandles;
        int32_t g_nextDirHandle = kDirHandleBase;
    }

    void fioDopen(uint8_t *rdram, R5900Context *ctx, PS2Runtime *runtime)
    {
        const uint32_t pathAddr = getRegU32(ctx, 4);
        const char *ps2Path = reinterpret_cast<const char *>(getConstMemPtr(rdram, pathAddr));
        if (!ps2Path || !runtime)
        {
            setReturnS32(ctx, -1);
            return;
        }

        std::filesystem::path hostPath;
        std::error_code ec;
        if (!runtime->vfs().resolveHostPath(ps2Path, currentVfsMounts(), hostPath) ||
            !std::filesystem::is_directory(hostPath, ec))
        {
            RUNTIME_LOG("fioDopen: '" << ps2Path << "' -> not a directory");
            setReturnS32(ctx, -1);
            return;
        }

        GuestDirHandle handle;
        // cdvdman lists disc files the way ISO 9660 records them, "NAME.EXT;1"; games build
        // lookup tables from these names (LCS appends ";1" to every name it looks up).
        handle.isoNames = (ps2Path[0] == 'c' || ps2Path[0] == 'C') &&
                          (std::strncmp(ps2Path + 1, "drom", 4) == 0 || std::strncmp(ps2Path + 1, "DROM", 4) == 0);
        for (const auto &item : std::filesystem::directory_iterator(hostPath, ec))
        {
            GuestDirEntry entry;
            entry.name = item.path().filename().string();
            entry.directory = item.is_directory(ec);
            entry.size = entry.directory ? 0u : static_cast<uint64_t>(item.file_size(ec));
            handle.entries.push_back(std::move(entry));
        }
        std::sort(handle.entries.begin(), handle.entries.end(),
                  [](const GuestDirEntry &a, const GuestDirEntry &b) { return a.name < b.name; });

        int32_t id = 0;
        {
            std::lock_guard<std::mutex> lock(g_dirMutex);
            id = g_nextDirHandle++;
            g_dirHandles[id] = std::move(handle);
        }
        RUNTIME_LOG("fioDopen: '" << ps2Path << "' -> " << hostPath.string() << " handle=" << id);
        setReturnS32(ctx, id);
    }

    void fioDread(uint8_t *rdram, R5900Context *ctx, PS2Runtime *runtime)
    {
        (void)runtime;
        const int32_t id = static_cast<int32_t>(getRegU32(ctx, 4));
        const uint32_t direntAddr = getRegU32(ctx, 5);
        uint8_t *dirent = getMemPtr(rdram, direntAddr);
        if (!dirent)
        {
            setReturnS32(ctx, -1);
            return;
        }

        GuestDirEntry entry;
        {
            std::lock_guard<std::mutex> lock(g_dirMutex);
            auto it = g_dirHandles.find(id);
            if (it == g_dirHandles.end())
            {
                setReturnS32(ctx, -1);
                return;
            }
            if (it->second.next >= it->second.entries.size())
            {
                setReturnS32(ctx, 0); // end of listing
                return;
            }
            entry = it->second.entries[it->second.next++];
            if (it->second.isoNames && !entry.directory && entry.name.find(';') == std::string::npos)
                entry.name += ";1";
        }

        std::memset(dirent, 0, kSceDirentSize);
        io_stat_t guest{};
        // Report the entry type in both conventions: iomanX-style S_IFDIR/S_IFREG (0x1000/0x2000,
        // what LCS's disc scan tests with mode & 0xF000) and the ioman-style flags (0x20/0x10)
        // fioGetstat uses. Neither set of type bits collides with the other's meaning.
        constexpr uint32_t kIomanXIfDir = 0x1000u;
        constexpr uint32_t kIomanXIfReg = 0x2000u;
        guest.mode = (entry.directory ? (kIomanXIfDir | kFioSoIfDir) : (kIomanXIfReg | kFioSoIfReg)) |
                     kFioSoIROth | kFioSoIXOth;
        guest.size = static_cast<uint32_t>(entry.size & 0xFFFFFFFFu);
        guest.hisize = static_cast<uint32_t>(entry.size >> 32u);
        std::memcpy(dirent, &guest, sizeof(guest));
        const size_t nameLen = std::min<size_t>(entry.name.size(), kSceDirentNameSize - 1u);
        std::memcpy(dirent + kSceDirentNameOffset, entry.name.data(), nameLen);
        ps2TraceGuestRangeWrite(rdram, direntAddr, kSceDirentSize, "fioDread", ctx);
        setReturnS32(ctx, static_cast<int32_t>(nameLen > 0 ? nameLen : 1));
    }

    void fioDclose(uint8_t *rdram, R5900Context *ctx, PS2Runtime *runtime)
    {
        (void)rdram;
        (void)runtime;
        const int32_t id = static_cast<int32_t>(getRegU32(ctx, 4));
        std::lock_guard<std::mutex> lock(g_dirMutex);
        setReturnS32(ctx, g_dirHandles.erase(id) ? 0 : -1);
    }
}
