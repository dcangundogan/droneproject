#include "render/replay/source.hpp"

#include "core/state.hpp"
#include "net/protocol.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <iostream>
#include <iterator>
#include <limits>
#include <new>
#include <stdexcept>
#include <system_error>

namespace drone::render {
namespace {

// On-disk sidecar header. Deliberately not using a packed/compiler-defined
// struct read as one blob for the *body* of the file (lengths of the JSONL
// re-encodes vary), but the header itself has no such variability: every
// field is 4- or 8-byte aligned at a monotonically increasing offset, so
// there is no compiler-inserted padding and sizeof(SidecarHeader) is a
// stable 40 bytes on every mainstream ABI.
struct SidecarHeader {
    char magic[4];
    std::uint32_t format_version;
    std::uint64_t source_size;
    std::int64_t source_mtime;
    std::uint64_t frames;
    std::uint64_t count;
};

// Pins the layout the rest of this file (and the sidecar-corruption tests,
// which poke specific byte offsets to simulate a damaged header) depends on.
static_assert(offsetof(SidecarHeader, magic) == 0);
static_assert(offsetof(SidecarHeader, format_version) == 4);
static_assert(offsetof(SidecarHeader, source_size) == 8);
static_assert(offsetof(SidecarHeader, source_mtime) == 16);
static_assert(offsetof(SidecarHeader, frames) == 24);
static_assert(offsetof(SidecarHeader, count) == 32);
static_assert(sizeof(SidecarHeader) == 40);

constexpr char kSidecarMagic[4] = {'D', 'V', 'R', '1'};
constexpr std::uint32_t kSidecarFormatVersion = 1;
// Guards read_length_prefixed against a corrupted/foreign length field
// driving an unbounded allocation; no legitimate meta or obstacles line
// approaches this size.
constexpr std::uint64_t kMaxSidecarLine = 256ULL * 1024 * 1024;

// Bytes each drone contributes per frame across the four float SoA fields
// (x, y, z, yaw) plus the two byte fields (armed, crashed).
constexpr double kBytesPerDroneField = 4.0 * 4.0 + 1.0 + 1.0;

// Validates header.frames/header.count against the sidecar's own remaining
// byte count *before* either one ever sizes or indexes a buffer. Unlike
// source_size/source_mtime -- which only prove the sidecar was plausibly
// written for this source at some point -- frames/count sit at their own
// offsets and can be corrupted independently, e.g. by a bit flip, while
// size/mtime stay valid. Two failure modes this guards against:
//   1. An inflated `frames` driving a multi-terabyte std::vector allocation
//      (std::bad_alloc/std::length_error escaping uncaught).
//   2. `frames * count` overflowing std::size_t and wrapping small, which
//      would undersize the buffers while drone_count_ (read from the
//      *unwrapped* count) still lets current() index past their end.
// The required-bytes check is done in double arithmetic -- the same idiom
// ProtocolDecoder::read_count uses against line.size() in protocol.cpp --
// so the check itself cannot overflow even for a header.frames/header.count
// combination that would overflow 64-bit integer arithmetic. The exact
// multiplication used to size the vectors is still checked separately,
// explicitly, right before it is performed.
[[nodiscard]] bool validate_sidecar_dimensions(
    const SidecarHeader& header, std::uint64_t body_bytes, std::size_t& out_frames,
    std::size_t& out_count
) noexcept {
    const double frames_d = static_cast<double>(header.frames);
    const double count_d = static_cast<double>(header.count);
    const double required_bytes =
        frames_d * (8.0 /* frame time */ + count_d * kBytesPerDroneField);
    // NaN-safe by construction (frames_d/count_d come from unsigned
    // integers, never NaN), but written as a positive comparison to match
    // this file's other bounds checks.
    if (!(required_bytes >= 0.0) || required_bytes > static_cast<double>(body_bytes)) {
        return false;
    }

    constexpr auto kMaxSize = std::numeric_limits<std::size_t>::max();
    if (header.frames > static_cast<std::uint64_t>(kMaxSize)) return false;
    if (header.count > static_cast<std::uint64_t>(kMaxSize)) return false;
    const auto frames = static_cast<std::size_t>(header.frames);
    const auto count = static_cast<std::size_t>(header.count);

    // Explicit overflow guard on frames * count -- checked, not computed
    // and left to wrap. (The required-bytes check above already rejects
    // any such pair against a real sidecar file, but the vector sizes
    // below need a concrete, safe std::size_t product.)
    if (count != 0 && frames > kMaxSize / count) return false;

    out_frames = frames;
    out_count = count;
    return true;
}

template <typename T>
void write_exact(std::ofstream& out, const std::vector<T>& data) {
    if (data.empty()) return;
    out.write(
        reinterpret_cast<const char*>(data.data()),
        static_cast<std::streamsize>(data.size() * sizeof(T))
    );
}

template <typename T>
[[nodiscard]] bool read_exact(std::ifstream& in, std::vector<T>& data) {
    if (data.empty()) return true;
    const auto bytes = static_cast<std::streamsize>(data.size() * sizeof(T));
    in.read(reinterpret_cast<char*>(data.data()), bytes);
    return static_cast<bool>(in) && in.gcount() == bytes;
}

void write_length_prefixed(std::ofstream& out, const std::string& text) {
    const auto len = static_cast<std::uint64_t>(text.size());
    out.write(reinterpret_cast<const char*>(&len), sizeof(len));
    if (!text.empty()) {
        out.write(text.data(), static_cast<std::streamsize>(text.size()));
    }
}

[[nodiscard]] bool read_length_prefixed(std::ifstream& in, std::string& text) {
    std::uint64_t len = 0;
    in.read(reinterpret_cast<char*>(&len), sizeof(len));
    if (!in) return false;
    if (len > kMaxSidecarLine) return false;
    text.resize(static_cast<std::size_t>(len));
    if (text.empty()) return true;
    in.read(text.data(), static_cast<std::streamsize>(text.size()));
    return static_cast<bool>(in) &&
        static_cast<std::size_t>(in.gcount()) == text.size();
}

// Returns an implementation-defined but stable integer for `path`'s mtime:
// stable enough to compare across two calls in the same process against the
// same, unmodified file, which is all a cache-freshness check needs.
[[nodiscard]] std::int64_t mtime_ticks(
    const std::filesystem::path& path, std::error_code& ec
) {
    const auto mtime = std::filesystem::last_write_time(path, ec);
    if (ec) return 0;
    return static_cast<std::int64_t>(mtime.time_since_epoch().count());
}

}  // namespace

ReplaySource::ReplaySource(const std::filesystem::path& jsonl) {
    std::error_code exists_ec;
    const bool readable =
        std::filesystem::exists(jsonl, exists_ec) && !exists_ec &&
        std::filesystem::is_regular_file(jsonl, exists_ec) && !exists_ec;
    if (!readable) {
        throw std::runtime_error(
            "ReplaySource: cannot read '" + jsonl.string() + "'"
        );
    }

    const auto sidecar = std::filesystem::path(jsonl).concat(".dvr");
    if (load_from_cache(sidecar, jsonl)) {
        return;
    }

    parse_jsonl(jsonl);
    write_cache(sidecar, jsonl);
}

const net::Meta& ReplaySource::meta() const noexcept { return meta_; }

const std::vector<Obstacle>& ReplaySource::obstacles() const noexcept {
    return obstacles_;
}

const ReplayStats& ReplaySource::stats() const noexcept { return stats_; }

bool ReplaySource::paused() const noexcept { return paused_; }

double ReplaySource::speed() const noexcept { return speed_; }

double ReplaySource::position() const noexcept { return position_; }

void ReplaySource::set_speed(double speed) noexcept {
    if (!(speed >= 0.25)) speed = 0.25;  // NaN-safe: `!(nan >= x)` is true.
    if (speed > 4.0) speed = 4.0;
    speed_ = speed;
}

void ReplaySource::set_paused(bool paused) noexcept { paused_ = paused; }

void ReplaySource::set_loop(bool loop) noexcept { loop_ = loop; }

void ReplaySource::seek(double sim_time) noexcept {
    const double duration = stats_.duration;
    if (sim_time < 0.0) sim_time = 0.0;
    if (sim_time > duration) sim_time = duration;
    position_ = sim_time;
}

void ReplaySource::advance(double wall_delta_seconds) noexcept {
    if (paused_) return;
    const double duration = stats_.duration;
    position_ += wall_delta_seconds * speed_;
    if (loop_) {
        if (duration > 0.0) {
            position_ = std::fmod(position_, duration);
            if (position_ < 0.0) position_ += duration;
        } else {
            position_ = 0.0;
        }
    } else {
        if (position_ > duration) position_ = duration;
        if (position_ < 0.0) position_ = 0.0;
    }
}

FrameView ReplaySource::current() const noexcept {
    FrameView view{};
    if (frame_times_.empty()) return view;

    // First frame time strictly greater than position_; the frame we want
    // is the one immediately before it, so an exact match on a frame's own
    // `t` resolves to that frame, not its predecessor.
    const auto it =
        std::upper_bound(frame_times_.begin(), frame_times_.end(), position_);
    const std::size_t idx = (it == frame_times_.begin())
        ? std::size_t{0}
        : static_cast<std::size_t>(std::distance(frame_times_.begin(), it) - 1);

    const std::size_t offset = idx * drone_count_;
    view.t = frame_times_[idx];
    view.count = drone_count_;
    view.x = pos_x_.data() + offset;
    view.y = pos_y_.data() + offset;
    view.z = pos_z_.data() + offset;
    view.yaw = yaw_.data() + offset;
    view.armed = armed_.data() + offset;
    view.crashed = crashed_.data() + offset;
    return view;
}

void ReplaySource::parse_jsonl(const std::filesystem::path& jsonl) {
    std::ifstream in(jsonl, std::ios::binary);
    if (!in.is_open()) {
        throw std::runtime_error(
            "ReplaySource: cannot open '" + jsonl.string() + "'"
        );
    }

    frame_times_.clear();
    pos_x_.clear();
    pos_y_.clear();
    pos_z_.clear();
    yaw_.clear();
    armed_.clear();
    crashed_.clear();
    obstacles_.clear();
    meta_ = net::Meta{};
    stats_ = ReplayStats{};
    drone_count_ = 0;

    std::error_code size_ec;
    const auto file_size = std::filesystem::file_size(jsonl, size_ec);

    std::string line;
    SwarmState scratch;  // reused across state lines to avoid reallocating
    bool have_count = false;

    while (std::getline(in, line)) {
        if (!line.empty() && line.back() == '\r') line.pop_back();
        if (line.find_first_not_of(" \t\r\n") == std::string::npos) {
            continue;  // blank line: ignored, not counted as skipped
        }

        switch (net::ProtocolDecoder::peek(line)) {
        case net::EnvelopeType::meta: {
            net::Meta decoded;
            if (net::ProtocolDecoder::meta(line, decoded)) {
                meta_ = std::move(decoded);
            } else {
                ++stats_.skipped_lines;
            }
            break;
        }
        case net::EnvelopeType::obstacles: {
            double time = 0.0;
            std::vector<Obstacle> decoded;
            if (net::ProtocolDecoder::obstacles(line, time, decoded)) {
                obstacles_ = std::move(decoded);
            } else {
                ++stats_.skipped_lines;
            }
            break;
        }
        case net::EnvelopeType::state: {
            double time = 0.0;
            if (!net::ProtocolDecoder::state(line, time, scratch)) {
                ++stats_.skipped_lines;
                break;
            }
            const std::size_t n = scratch.size();
            if (!have_count) {
                have_count = true;
                drone_count_ = n;
                // Estimated total frame count: file size divided by this
                // (the first successfully decoded state line's) length.
                // State lines dominate a recording's byte count, so this
                // keeps the SoA vectors from repeatedly reallocating
                // without wildly over-reserving off the tiny meta line.
                const std::size_t line_len = std::max<std::size_t>(line.size(), 1);
                const std::size_t frames_hint = size_ec
                    ? std::size_t{64}
                    : std::max<std::size_t>(file_size / line_len, 1);
                frame_times_.reserve(frames_hint);
                pos_x_.reserve(frames_hint * n);
                pos_y_.reserve(frames_hint * n);
                pos_z_.reserve(frames_hint * n);
                yaw_.reserve(frames_hint * n);
                armed_.reserve(frames_hint * n);
                crashed_.reserve(frames_hint * n);
            }
            if (n != drone_count_) {
                // Drone count cannot change mid-recording.
                ++stats_.skipped_lines;
                break;
            }
            frame_times_.push_back(time);
            pos_x_.insert(pos_x_.end(), scratch.x.begin(), scratch.x.end());
            pos_y_.insert(pos_y_.end(), scratch.y.begin(), scratch.y.end());
            pos_z_.insert(pos_z_.end(), scratch.z.begin(), scratch.z.end());
            yaw_.insert(yaw_.end(), scratch.yaw.begin(), scratch.yaw.end());
            armed_.insert(armed_.end(), scratch.armed.begin(), scratch.armed.end());
            crashed_.insert(
                crashed_.end(), scratch.crashed.begin(), scratch.crashed.end()
            );
            ++stats_.frames;
            break;
        }
        case net::EnvelopeType::unknown:
        default:
            ++stats_.skipped_lines;
            break;
        }
    }

    stats_.duration = frame_times_.empty()
        ? 0.0
        : *std::max_element(frame_times_.begin(), frame_times_.end());
    stats_.from_cache = false;
}

bool ReplaySource::load_from_cache(
    const std::filesystem::path& sidecar, const std::filesystem::path& jsonl
) {
    std::error_code exists_ec;
    if (!std::filesystem::exists(sidecar, exists_ec) || exists_ec) return false;

    std::error_code sidecar_size_ec;
    const auto sidecar_size =
        static_cast<std::uint64_t>(std::filesystem::file_size(sidecar, sidecar_size_ec));
    if (sidecar_size_ec) return false;

    std::ifstream in(sidecar, std::ios::binary);
    if (!in.is_open()) return false;

    SidecarHeader header{};
    in.read(reinterpret_cast<char*>(&header), sizeof(header));
    if (!in || in.gcount() != static_cast<std::streamsize>(sizeof(header))) {
        return false;
    }
    if (std::memcmp(header.magic, kSidecarMagic, sizeof(kSidecarMagic)) != 0) {
        return false;
    }
    if (header.format_version != kSidecarFormatVersion) return false;

    std::error_code size_ec;
    const auto actual_size =
        static_cast<std::uint64_t>(std::filesystem::file_size(jsonl, size_ec));
    if (size_ec || header.source_size != actual_size) return false;

    std::error_code mtime_ec;
    const auto actual_mtime = mtime_ticks(jsonl, mtime_ec);
    if (mtime_ec || header.source_mtime != actual_mtime) return false;

    // frames/count sit at their own offsets and can be corrupted
    // independently of source_size/source_mtime matching -- validated
    // against the sidecar's actual remaining bytes before either one sizes
    // or indexes a buffer. See validate_sidecar_dimensions for why.
    const auto header_bytes = static_cast<std::uint64_t>(sizeof(SidecarHeader));
    const std::uint64_t body_bytes =
        sidecar_size > header_bytes ? sidecar_size - header_bytes : 0;
    std::size_t frames = 0;
    std::size_t count = 0;
    if (!validate_sidecar_dimensions(header, body_bytes, frames, count)) return false;

    std::vector<double> frame_times;
    std::vector<float> pos_x;
    std::vector<float> pos_y;
    std::vector<float> pos_z;
    std::vector<float> yaw;
    std::vector<unsigned char> armed;
    std::vector<unsigned char> crashed;
    try {
        const std::size_t element_count = frames * count;  // overflow-checked above
        frame_times.resize(frames);
        pos_x.resize(element_count);
        pos_y.resize(element_count);
        pos_z.resize(element_count);
        yaw.resize(element_count);
        armed.resize(element_count);
        crashed.resize(element_count);
    } catch (const std::bad_alloc&) {
        // Dimensions passed the sanity check above but the allocation still
        // failed (e.g. genuine memory pressure). This must not leak a
        // std::bad_alloc out of the constructor when the documented
        // contract is std::runtime_error.
        throw std::runtime_error(
            "ReplaySource: allocation failed reading sidecar '" + sidecar.string() + "'"
        );
    } catch (const std::length_error&) {
        throw std::runtime_error(
            "ReplaySource: allocation failed reading sidecar '" + sidecar.string() + "'"
        );
    }

    if (!read_exact(in, frame_times)) return false;
    if (!read_exact(in, pos_x)) return false;
    if (!read_exact(in, pos_y)) return false;
    if (!read_exact(in, pos_z)) return false;
    if (!read_exact(in, yaw)) return false;
    if (!read_exact(in, armed)) return false;
    if (!read_exact(in, crashed)) return false;

    std::string obstacles_line;
    if (!read_length_prefixed(in, obstacles_line)) return false;
    std::vector<Obstacle> decoded_obstacles;
    double obstacles_time = 0.0;
    if (!net::ProtocolDecoder::obstacles(
            obstacles_line, obstacles_time, decoded_obstacles
        )) {
        return false;
    }

    std::string meta_line;
    if (!read_length_prefixed(in, meta_line)) return false;
    net::Meta decoded_meta;
    if (!net::ProtocolDecoder::meta(meta_line, decoded_meta)) return false;

    frame_times_ = std::move(frame_times);
    pos_x_ = std::move(pos_x);
    pos_y_ = std::move(pos_y);
    pos_z_ = std::move(pos_z);
    yaw_ = std::move(yaw);
    armed_ = std::move(armed);
    crashed_ = std::move(crashed);
    obstacles_ = std::move(decoded_obstacles);
    meta_ = std::move(decoded_meta);
    drone_count_ = count;

    stats_ = ReplayStats{};
    stats_.frames = frames;
    stats_.skipped_lines = 0;  // not recorded by the sidecar
    stats_.duration = frame_times_.empty()
        ? 0.0
        : *std::max_element(frame_times_.begin(), frame_times_.end());
    stats_.from_cache = true;

    return true;
}

void ReplaySource::write_cache(
    const std::filesystem::path& sidecar, const std::filesystem::path& jsonl
) const {
    std::error_code size_ec;
    const auto size = std::filesystem::file_size(jsonl, size_ec);
    if (size_ec) {
        std::cerr << "ReplaySource: cannot stat '" << jsonl.string()
                   << "' for sidecar write: " << size_ec.message() << '\n';
        return;
    }
    std::error_code mtime_ec;
    const auto mtime = mtime_ticks(jsonl, mtime_ec);
    if (mtime_ec) {
        std::cerr << "ReplaySource: cannot stat mtime of '" << jsonl.string()
                   << "' for sidecar write: " << mtime_ec.message() << '\n';
        return;
    }

    std::ofstream out(sidecar, std::ios::binary | std::ios::trunc);
    if (!out.is_open()) {
        std::cerr << "ReplaySource: failed to open '" << sidecar.string()
                   << "' for sidecar write\n";
        return;
    }

    SidecarHeader header{};
    std::memcpy(header.magic, kSidecarMagic, sizeof(kSidecarMagic));
    header.format_version = kSidecarFormatVersion;
    header.source_size = static_cast<std::uint64_t>(size);
    header.source_mtime = mtime;
    header.frames = static_cast<std::uint64_t>(stats_.frames);
    header.count = static_cast<std::uint64_t>(drone_count_);
    out.write(reinterpret_cast<const char*>(&header), sizeof(header));

    write_exact(out, frame_times_);
    write_exact(out, pos_x_);
    write_exact(out, pos_y_);
    write_exact(out, pos_z_);
    write_exact(out, yaw_);
    write_exact(out, armed_);
    write_exact(out, crashed_);

    net::ProtocolEncoder encoder(drone_count_);
    const std::string obstacles_line = encoder.obstacles(0.0, obstacles_);
    write_length_prefixed(out, obstacles_line);
    const std::string meta_line = encoder.meta(meta_);
    write_length_prefixed(out, meta_line);

    if (!out) {
        std::cerr << "ReplaySource: sidecar write failed for '"
                   << sidecar.string() << "'\n";
    }
}

}  // namespace drone::render
