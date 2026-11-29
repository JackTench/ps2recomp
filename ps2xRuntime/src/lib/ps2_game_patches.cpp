#include "runtime/ps2_game_patches.h"

#include <algorithm>
#include <cctype>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <map>
#include <mutex>
#include <vector>

namespace ps2patch
{
    namespace
    {
        std::string trim(std::string s)
        {
            const auto notSpace = [](unsigned char c)
            { return !std::isspace(c); };
            s.erase(s.begin(), std::find_if(s.begin(), s.end(), notSpace));
            s.erase(std::find_if(s.rbegin(), s.rend(), notSpace).base(), s.end());
            return s;
        }

        std::string lower(std::string s)
        {
            std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c)
                           { return static_cast<char>(std::tolower(c)); });
            return s;
        }

        struct SettingsStore
        {
            std::map<std::string, std::string> values;
            std::string path;
            bool loaded = false;
        };

        SettingsStore &store()
        {
            static SettingsStore s;
            static std::once_flag once;
            std::call_once(once, []()
                           {
                const char *env = std::getenv("PS2X_SETTINGS");
                s.path = env && *env ? env : "ps2x_settings.ini";
                std::ifstream in(s.path);
                if (!in)
                    return;
                s.loaded = true;
                std::string line, section;
                while (std::getline(in, line))
                {
                    const size_t comment = line.find_first_of("#;");
                    if (comment != std::string::npos)
                        line.resize(comment);
                    line = trim(line);
                    if (line.empty())
                        continue;
                    if (line.front() == '[' && line.back() == ']')
                    {
                        section = lower(trim(line.substr(1, line.size() - 2)));
                        continue;
                    }
                    const size_t eq = line.find('=');
                    if (eq == std::string::npos)
                        continue;
                    std::string key = lower(trim(line.substr(0, eq)));
                    if (!section.empty())
                        key = section + "." + key;
                    s.values[key] = trim(line.substr(eq + 1));
                } });
            return s;
        }

        std::vector<Patch> &patches()
        {
            static std::vector<Patch> list;
            return list;
        }

        std::map<uint32_t, GuestFunction> &originals()
        {
            static std::map<uint32_t, GuestFunction> map;
            return map;
        }
    }

    bool Settings::has(const std::string &key) const
    {
        return store().values.count(lower(key)) != 0;
    }

    std::string Settings::string(const std::string &key, const std::string &fallback) const
    {
        const auto &values = store().values;
        const auto it = values.find(lower(key));
        return it == values.end() ? fallback : it->second;
    }

    bool Settings::flag(const std::string &key, bool fallback) const
    {
        if (!has(key))
            return fallback;
        const std::string v = lower(string(key));
        if (v == "on" || v == "true" || v == "yes" || v == "1")
            return true;
        if (v == "off" || v == "false" || v == "no" || v == "0")
            return false;
        std::cerr << "[patches] " << key << " = " << v << ": expected on/off" << std::endl;
        return fallback;
    }

    double Settings::number(const std::string &key, double fallback) const
    {
        if (!has(key))
            return fallback;
        const std::string v = string(key);
        char *end = nullptr;
        const double d = std::strtod(v.c_str(), &end);
        if (end == v.c_str())
        {
            std::cerr << "[patches] " << key << " = " << v << ": expected a number" << std::endl;
            return fallback;
        }
        return d;
    }

    const Settings &settings()
    {
        static Settings s;
        return s;
    }

    bool PatchContext::flag(const std::string &key, bool fallback) const
    {
        return settings().flag(std::string(m_id) + "." + key, fallback);
    }

    double PatchContext::number(const std::string &key, double fallback) const
    {
        return settings().number(std::string(m_id) + "." + key, fallback);
    }

    std::string PatchContext::string(const std::string &key, const std::string &fallback) const
    {
        return settings().string(std::string(m_id) + "." + key, fallback);
    }

    bool PatchContext::replace(uint32_t address, GuestFunction fn)
    {
        if (!m_runtime.replaceFunction(address, fn))
        {
            std::cerr << "[patches] " << m_id << ": cannot replace 0x" << std::hex << address << std::dec << std::endl;
            return false;
        }
        return true;
    }

    bool PatchContext::hook(uint32_t address, GuestFunction fn)
    {
        if (!m_runtime.hasFunction(address))
        {
            std::cerr << "[patches] " << m_id << ": no game function at 0x" << std::hex << address << " to hook" << std::dec
                      << std::endl;
            return false;
        }
        auto &map = originals();
        if (!map.count(address)) // a second hook on the same function chains to the first one's original
            map[address] = m_runtime.lookupFunction(address);
        return replace(address, fn);
    }

    GuestFunction original(uint32_t address)
    {
        const auto &map = originals();
        const auto it = map.find(address);
        return it == map.end() ? nullptr : it->second;
    }

    bool registerPatch(const Patch &patch)
    {
        patches().push_back(patch);
        return true;
    }

    void applyPatches(PS2Runtime &runtime)
    {
        static bool applied = false;
        if (applied)
            return;
        applied = true;
        if (patches().empty())
            return;
        const SettingsStore &s = store();
        std::cerr << "[patches] settings: " << (s.loaded ? s.path : s.path + " (not found, using defaults)") << std::endl;
        for (const Patch &patch : patches())
        {
            const std::string id = patch.id;
            const bool enabled = settings().flag("patch." + id, patch.enabledByDefault);
            std::cerr << "[patches] " << (enabled ? "on " : "off") << "  " << id << ": " << patch.description << std::endl;
            if (enabled && patch.apply)
            {
                PatchContext context(runtime, patch.id);
                patch.apply(context);
            }
        }
    }
}
