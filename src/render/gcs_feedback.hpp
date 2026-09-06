#pragma once

#include <cstddef>
#include <string>
#include <utility>
#include <vector>

namespace drone::render {

enum class FeedbackSeverity { info, success, warning, error };

// Values match the section combo order in gcs_panel.cpp.
enum class GcsSection {
    overview = 0, swarm = 1, drones = 2, mission = 3, telemetry = 4, events = 5
};

struct FeedbackEntry {
    double at = 0.0;
    FeedbackSeverity severity = FeedbackSeverity::info;
    GcsSection section = GcsSection::overview;
    std::string text;
};

// What the operator is told, addressed to the section that produced it. The
// panel used to share one 96-character buffer across every section, so an
// error raised in MISSION was overwritten by the next order issued in SWARM
// and a failure in the drone inspector was reported in a window the operator
// was not looking at.
//
// Entries expire on their own: a stale "queued" line next to a command that has
// since failed is worse than no line at all.
class FeedbackLog {
public:
    static constexpr std::size_t capacity = 16;
    static constexpr double lifetime_seconds = 8.0;

    void push(FeedbackEntry entry) {
        if (entries_.size() == capacity) entries_.erase(entries_.begin());
        entries_.push_back(std::move(entry));
    }

    // Pointers into the log. They are invalidated by the next push, so a caller
    // must render the result before issuing anything else -- which is what the
    // panel does, once per section per frame.
    [[nodiscard]] std::vector<const FeedbackEntry*> visible(
        GcsSection section, double now) const {
        std::vector<const FeedbackEntry*> result;
        for (const FeedbackEntry& entry : entries_) {
            if (entry.section != section) continue;
            if (now - entry.at > lifetime_seconds) continue;
            result.push_back(&entry);
        }
        return result;
    }

private:
    std::vector<FeedbackEntry> entries_;
};

}  // namespace drone::render
