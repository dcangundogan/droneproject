#include "app/view_options.hpp"
#include "render/window.hpp"

#include <glad/gl.h>

#include <cstdint>
#include <exception>
#include <iostream>

int main(int argc, char** argv) {
    try {
        const auto options = drone::parse_view_options(argc, argv);
        if (options.show_help) {
            std::cout << drone::view_usage();
            return 0;
        }

        drone::render::Window window({options.width, options.height, "Drone Swarm"});
        std::uint64_t frame = 0;
        while (!window.should_close() && (options.frames == 0 || frame < options.frames)) {
            window.poll();
            glViewport(0, 0, window.width(), window.height());
            glClearColor(0.025F, 0.055F, 0.075F, 1.0F);
            glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
            window.swap();
            ++frame;
        }

        if (options.screenshot.has_value() && !window.save_screenshot(*options.screenshot)) {
            throw std::runtime_error("could not write screenshot: " +
                                     options.screenshot->string());
        }
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "drone-view: " << error.what() << '\n';
        return 2;
    }
}
