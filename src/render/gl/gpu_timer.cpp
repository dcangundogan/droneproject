#include "render/gl/gpu_timer.hpp"

namespace drone::render {

GpuTimer::GpuTimer(Profiler& profiler, Stage stage)
    : profiler_(profiler), stage_(stage) {
    glCreateQueries(GL_TIME_ELAPSED, static_cast<GLsizei>(queries_.size()), queries_.data());
}

GpuTimer::~GpuTimer() {
    if (active_) glEndQuery(GL_TIME_ELAPSED);
    glDeleteQueries(static_cast<GLsizei>(queries_.size()), queries_.data());
}

bool GpuTimer::begin() noexcept {
    if (active_) return false;
    if (pending_[slot_]) {
        GLint available = GL_FALSE;
        glGetQueryObjectiv(queries_[slot_], GL_QUERY_RESULT_AVAILABLE, &available);
        if (available != GL_TRUE) return false;

        GLuint64 nanoseconds = 0;
        glGetQueryObjectui64v(queries_[slot_], GL_QUERY_RESULT, &nanoseconds);
        profiler_.add_gpu_sample(stage_, static_cast<double>(nanoseconds) / 1'000'000.0);
        pending_[slot_] = false;
    }

    glBeginQuery(GL_TIME_ELAPSED, queries_[slot_]);
    active_ = true;
    return true;
}

void GpuTimer::end() noexcept {
    if (!active_) return;
    glEndQuery(GL_TIME_ELAPSED);
    pending_[slot_] = true;
    slot_ = (slot_ + 1) % ring_depth_;
    active_ = false;
}

}  // namespace drone::render
