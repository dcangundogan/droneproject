#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <vector>

namespace drone::render {

class SelectionState {
public:
    explicit SelectionState(std::size_t reserved = 64) {
        selected_.reserve(reserved);
    }

    [[nodiscard]] std::span<const std::size_t> indices() const noexcept {
        return selected_;
    }
    [[nodiscard]] std::optional<std::size_t> primary() const noexcept {
        return primary_;
    }
    [[nodiscard]] bool empty() const noexcept { return selected_.empty(); }
    [[nodiscard]] std::uint64_t revision() const noexcept { return revision_; }
    [[nodiscard]] bool contains(std::size_t index) const noexcept {
        return std::binary_search(selected_.begin(), selected_.end(), index);
    }

    void clear() noexcept {
        if (selected_.empty()) return;
        selected_.clear();
        primary_.reset();
        ++revision_;
    }

    void select_only(std::size_t index) {
        if (selected_.size() == 1 && selected_.front() == index) {
            primary_ = index;
            return;
        }
        selected_.clear();
        selected_.push_back(index);
        primary_ = index;
        ++revision_;
    }

    void add(std::size_t index) {
        const auto position = std::lower_bound(selected_.begin(), selected_.end(), index);
        if (position == selected_.end() || *position != index) {
            selected_.insert(position, index);
            ++revision_;
        }
        primary_ = index;
    }

    void remove(std::size_t index) noexcept {
        const auto position = std::lower_bound(selected_.begin(), selected_.end(), index);
        if (position == selected_.end() || *position != index) return;
        selected_.erase(position);
        ++revision_;
        if (primary_ == index) {
            primary_ = selected_.empty()
                ? std::nullopt
                : std::optional<std::size_t>{selected_.back()};
        }
    }

    void toggle(std::size_t index) {
        contains(index) ? remove(index) : add(index);
    }

    void set(std::span<const std::size_t> indices) {
        const auto previous = selected_;
        selected_.assign(indices.begin(), indices.end());
        std::sort(selected_.begin(), selected_.end());
        selected_.erase(std::unique(selected_.begin(), selected_.end()), selected_.end());
        primary_ = selected_.empty()
            ? std::nullopt
            : std::optional<std::size_t>{selected_.back()};
        if (selected_ != previous) ++revision_;
    }

    bool move_primary(std::ptrdiff_t delta, std::size_t count) {
        if (count == 0) {
            clear();
            return false;
        }
        const bool had_primary = primary_.has_value();
        const std::size_t current = primary_.value_or(0);
        const auto signed_current = static_cast<std::ptrdiff_t>(
            std::min(current, count - 1));
        const auto maximum = static_cast<std::ptrdiff_t>(count - 1);
        const auto next = static_cast<std::size_t>(
            std::clamp(signed_current + delta, std::ptrdiff_t{0}, maximum));
        select_only(next);
        return next != current || !had_primary;
    }

    void trim(std::size_t count) noexcept {
        const auto first_invalid = std::lower_bound(selected_.begin(), selected_.end(), count);
        const bool changed = first_invalid != selected_.end();
        selected_.erase(first_invalid, selected_.end());
        if (changed) ++revision_;
        if (primary_.has_value() && *primary_ >= count) {
            primary_ = selected_.empty()
                ? std::nullopt
                : std::optional<std::size_t>{selected_.back()};
        }
    }

private:
    std::vector<std::size_t> selected_;
    std::optional<std::size_t> primary_;
    std::uint64_t revision_ = 0;
};

}  // namespace drone::render
