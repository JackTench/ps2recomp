#pragma once

#include <cstdint>
#include <filesystem>
#include <memory>
#include <optional>

namespace ps2x::iop
{
    class IopHost;
}

namespace ps2x::iop::detail
{
    struct IopCpuState;
    class IopKernel;
    class IopMemory;

    class IopCdvd
    {
    public:
        struct CompletionCallback
        {
            uint32_t address = 0u;
            uint32_t gp = 0u;
            uint32_t reason = 0u;
        };

        IopCdvd(IopHost &host, IopMemory &memory, IopKernel &kernel);
        ~IopCdvd();

        IopCdvd(const IopCdvd &) = delete;
        IopCdvd &operator=(const IopCdvd &) = delete;

        void reset() noexcept;

        [[nodiscard]] bool dispatchImport(uint16_t ordinal, IopCpuState &cpu);
        [[nodiscard]] std::optional<CompletionCallback> takeCompletionCallback() noexcept;
        // LSN of a host file on the virtual disc that cdvdman serves from the CD root folder, or nullopt
        // when the file is not on it or a real disc image is configured (its LSNs come from the image).
        [[nodiscard]] std::optional<uint32_t> discFileLsn(const std::filesystem::path &hostPath);

    private:
        class Impl;
        std::unique_ptr<Impl> m_impl;
    };
}
