#include "render/multisample_target.hpp"

#include <glad/gl.h>

#include <algorithm>
#include <stdexcept>

namespace drone::render {

namespace {

[[nodiscard]] bool valid_sample_count(int samples) noexcept {
    return samples == 0 || samples == 2 || samples == 4 || samples == 8;
}

}  // namespace

MultisampleTarget::MultisampleTarget(int samples) {
    glGetIntegerv(GL_MAX_SAMPLES, &maximum_samples_);
    maximum_samples_ = std::max(maximum_samples_, 1);
    set_samples(samples);
}

MultisampleTarget::~MultisampleTarget() { destroy(); }

void MultisampleTarget::destroy() noexcept {
    if (depth_ != 0) glDeleteRenderbuffers(1, &depth_);
    if (color_ != 0) glDeleteRenderbuffers(1, &color_);
    if (framebuffer_ != 0) glDeleteFramebuffers(1, &framebuffer_);
    depth_ = 0;
    color_ = 0;
    framebuffer_ = 0;
    width_ = 0;
    height_ = 0;
}

void MultisampleTarget::set_samples(int samples) {
    if (!valid_sample_count(samples)) {
        throw std::invalid_argument("MSAA samples must be 0, 2, 4, or 8");
    }
    if (samples > maximum_samples_) {
        throw std::runtime_error(
            "requested MSAA level exceeds GL_MAX_SAMPLES");
    }
    if (samples_ == samples) return;
    samples_ = samples;
    dirty_ = true;
}

void MultisampleTarget::recreate(int width, int height) {
    destroy();
    if (samples_ == 0 || width <= 0 || height <= 0) {
        dirty_ = false;
        return;
    }

    glCreateRenderbuffers(1, &color_);
    glNamedRenderbufferStorageMultisample(
        color_, samples_, GL_RGBA8, width, height);
    glCreateRenderbuffers(1, &depth_);
    glNamedRenderbufferStorageMultisample(
        depth_, samples_, GL_DEPTH_COMPONENT24, width, height);
    glCreateFramebuffers(1, &framebuffer_);
    glNamedFramebufferRenderbuffer(
        framebuffer_, GL_COLOR_ATTACHMENT0, GL_RENDERBUFFER, color_);
    glNamedFramebufferRenderbuffer(
        framebuffer_, GL_DEPTH_ATTACHMENT, GL_RENDERBUFFER, depth_);
    if (glCheckNamedFramebufferStatus(framebuffer_, GL_FRAMEBUFFER) !=
        GL_FRAMEBUFFER_COMPLETE) {
        destroy();
        throw std::runtime_error("could not create multisample framebuffer");
    }
    width_ = width;
    height_ = height;
    dirty_ = false;
}

void MultisampleTarget::begin(int width, int height) {
    if (dirty_ || width != width_ || height != height_) recreate(width, height);
    glBindFramebuffer(GL_FRAMEBUFFER, samples_ == 0 ? 0 : framebuffer_);
}

void MultisampleTarget::resolve(int width, int height) noexcept {
    if (samples_ != 0 && framebuffer_ != 0 && width > 0 && height > 0) {
        glBlitNamedFramebuffer(
            framebuffer_, 0, 0, 0, width, height, 0, 0, width, height,
            GL_COLOR_BUFFER_BIT, GL_NEAREST);
    }
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
}

}  // namespace drone::render
