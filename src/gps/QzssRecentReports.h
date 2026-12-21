#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace QzssDcr
{
struct RecentReport {
    uint64_t id;
    uint16_t displayedParts;
    bool used : 1;
    bool onLoRa : 1;
    bool displayComplete : 1;
    uint16_t sentParts = 0;
};

class RecentReports
{
  public:
    static constexpr std::size_t CAPACITY = 64;
    using EntryArray = std::array<RecentReport, CAPACITY>;

    RecentReport *find(uint64_t id)
    {
        for (auto &report : reports) {
            if (report.used && report.id == id)
                return &report;
        }
        return nullptr;
    }

    RecentReport &remember(uint64_t id)
    {
        if (auto *report = find(id))
            return *report;

        auto &report = reports[next];
        report = {id, 0, true, false, false, 0};
        next = (next + 1) % reports.size();
        return report;
    }

    const EntryArray &entries() const { return reports; }
    std::size_t nextIndex() const { return next; }

    void restore(const EntryArray &entries, std::size_t nextIndex)
    {
        reports = entries;
        next = nextIndex;
    }

  private:
    EntryArray reports{};
    std::size_t next = 0;
};
} // namespace QzssDcr
