#include "collision_engine.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <iostream>

using namespace collision_engine;

namespace {

template<class Evaluate>
void benchmark(const char* label, Evaluate evaluate) {
    constexpr std::size_t iterations = 200000;
    std::array<double, 5> times{};
    double checksum = 0;
    for (std::size_t i = 0; i < 1000; ++i) {
        checksum += evaluate(i);
    }
    for (double& time : times) {
        const auto start = std::chrono::steady_clock::now();
        for (std::size_t i = 0; i < iterations; ++i) {
            checksum += evaluate(i);
        }
        const auto elapsed = std::chrono::steady_clock::now() - start;
        time = std::chrono::duration<double, std::nano>(elapsed).count() / iterations;
    }
    std::sort(times.begin(), times.end());
    std::cout << label << ": " << times[times.size() / 2] << " ns/evaluation (median, checksum "
              << checksum << ")\n";
}

}  // namespace

int main() {
    const ContactProperties p{150000, 20000, .8, .1, -.12};
    RectangleBody ego{{0, 0}, 4, 2, 0, {}, {10, 0}, .3};
    RectangleBody ghost{{3.4, .4}, 4, 2, -.21, {}, {5, 0}, -.2};
    benchmark("Pairwise, overlapping with friction", [&](std::size_t i) {
        ghost.center_of_mass.x = 2.8 + .001 * static_cast<double>(i % 1024);
        return resolve_collision(ego, ghost, p).a.fx;
    });

    WallCircuit circuit;
    circuit.closed = false;
    for (int i = -500; i < 500; ++i) {
        circuit.segments.push_back({{2.0 * i, 1.15}, 2.1, .5, 0});
    }
    const auto init = std::chrono::steady_clock::now();
    const StaticWalls walls({circuit});
    std::cout << "Wall index initialization: "
              << std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - init).count()
              << " ms\n";
    std::vector<RectangleBody> ghosts(10, ghost);
    for (std::size_t i = 1; i < ghosts.size(); ++i) {
        ghosts[i].center_of_mass.x += 8 * static_cast<double>(i);
    }
    benchmark("Scenario, 1000 indexed walls and 10 ghosts", [&](std::size_t i) {
        ego.center_of_mass.x = -.3 + .001 * static_cast<double>(i % 1024);
        const auto load = evaluate_ego(ego, ghosts, walls, p);
        return load.fx + load.mx + load.my + load.mz;
    });
}
