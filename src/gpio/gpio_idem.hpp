#ifndef GPIO_IDEM_H_
#define GPIO_IDEM_H_

/**
 * @file gpio_idem.hpp
 * @brief D16 (MP-0443): persisted result cache for actuation invokes.
 *        CModule's idempotency cache keeps the last 64 {id -> result}
 *        in memory only - a module restart forgets them, so a resent
 *        actuation invoke (payload.release, gpio.write, a pin pulse)
 *        would actuate the pin a second time. This store keeps
 *        successful actuation results in a JSON file; a replayed id
 *        after a restart returns the stored result without calling the
 *        handler. std::filesystem IO only - no WiringPi, no bus;
 *        covered by src/gpio/test/test_gpio_idem.cpp.
 */

#include <deque>
#include <filesystem>
#include <fstream>
#include <map>
#include <mutex>
#include <optional>
#include <string>

#include "../de_common/de_databus/cap_schema.hpp"

namespace de
{
namespace gpio
{

/// mirrors the in-memory CModule bound (PROTOCOL.md 6544: last 64 ids)
constexpr size_t GPIO_IDEM_MAX = 64;

/**
 * @brief invoke id -> successful result, persisted as
 *        {"v":1,"entries":[{"id":..,"result":..},..]}. FIFO-trimmed at
 *        GPIO_IDEM_MAX; only successes are recorded so a failed
 *        actuation still retries on a resend. A missing or corrupt
 *        file loads empty - the worst case is a re-actuation, the same
 *        as the pre-fix behaviour. Writes are atomic (tmp + rename).
 */
class CGpioActuationCache
{
    public:
        /// point the store at a file and load whatever is there now
        void load (const std::string& path)
        {
            std::lock_guard<std::mutex> lock(m_lock);
            m_path = path;
            m_results.clear();
            m_order.clear();

            std::ifstream in(path);
            if (!in.good()) return;
            try
            {
                const Json_de j = Json_de::parse(in);
                if (!j.contains("entries") || !j["entries"].is_array()) return;
                for (const Json_de& e : j["entries"])
                {
                    if (!e.contains("id") || !e["id"].is_string() ||
                        !e.contains("result")) continue;
                    const std::string id = e["id"].get<std::string>();
                    m_results[id] = e["result"];
                    m_order.push_back(id);
                }
                while (m_order.size() > GPIO_IDEM_MAX) popOldestLocked();
            }
            catch (...)
            {
                // corrupt file: start empty, same as the pre-fix state
                m_results.clear();
                m_order.clear();
            }
        }

        /// the stored result for a replayed id, or std::nullopt
        std::optional<Json_de> find (const std::string& id) const
        {
            std::lock_guard<std::mutex> lock(m_lock);
            const auto it = m_results.find(id);
            if (it == m_results.end()) return std::nullopt;
            return it->second;
        }

        /// remember a successful actuation and persist it atomically
        void record (const std::string& id, const Json_de& result)
        {
            std::lock_guard<std::mutex> lock(m_lock);
            if (m_results.find(id) == m_results.end())
                m_order.push_back(id);
            m_results[id] = result;
            while (m_order.size() > GPIO_IDEM_MAX) popOldestLocked();
            saveLocked();
        }

        /// test/status visibility: how many ids the store holds
        size_t size () const
        {
            std::lock_guard<std::mutex> lock(m_lock);
            return m_results.size();
        }

    private:
        void popOldestLocked ()
        {
            m_results.erase(m_order.front());
            m_order.pop_front();
        }

        void saveLocked () const
        {
            if (m_path.empty()) return;
            Json_de j;
            j["v"] = 1;
            j["entries"] = Json_de::array();
            for (const std::string& id : m_order)
                j["entries"].push_back(
                    {{"id", id}, {"result", m_results.at(id)}});
            const std::string tmp = m_path + ".tmp";
            {
                std::ofstream out(tmp, std::ios::trunc);
                if (!out.good()) return;
                out << j.dump();
            }
            std::error_code ec;
            std::filesystem::rename(tmp, m_path, ec);
        }

        std::string m_path;
        std::deque<std::string> m_order;
        std::map<std::string, Json_de> m_results;
        mutable std::mutex m_lock;
};

}
}

#endif
