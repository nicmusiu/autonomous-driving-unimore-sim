#include "collision_engine.hpp"

#include <iostream>

int main() {
    using namespace collision_engine;
    // Initialize once. This rectangle is a standalone wall, so it gets its own circuit.
    const StaticWalls walls({{{{{30, -3}, 50, 1, 0}}, false}});
    const ContactProperties settings{150000, 20000, 1.2, 0.1, -0.12};
    RectangleBody ego{{0, 0}, 4.5, 1.8, 0, {0.1, 0}, {15, 0}, 0};
    std::vector<RectangleBody> ghosts{{{4, 0}, 4.5, 1.8, 0, {0.1, 0}, {10, 0}, 0}};

    // In a host, replace ego and ghost states with fresh world/CoM values each step.
    constexpr double step = 0.001;
    for (int tick = 0; tick < 3; ++tick) {
        const Wrench load = evaluate_ego(ego, ghosts, walls, settings);
        std::cout << load.fx << ' ' << load.fy << ' ' << load.fz << ' '
                  << load.mx << ' ' << load.my << ' ' << load.mz << '\n';
        // Example prescribed motion. An actual host applies the wrench to ego only.
        ego.center_of_mass.x += ego.velocity.x * step;
        ghosts.front().center_of_mass.x += ghosts.front().velocity.x * step;
    }
}
