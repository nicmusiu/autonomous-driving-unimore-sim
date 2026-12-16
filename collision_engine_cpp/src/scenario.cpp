#include "pairwise.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace collision_engine {
namespace {

// Integer cells are closed at the upper bound for broad-phase purposes.
template<class Cell, class Visit>
void visit_cells(Cell lo, Cell hi, Visit visit) {
    for (auto x = lo.first;; ++x) {
        for (auto y = lo.second;; ++y) {
            visit(Cell{x, y});
            if (y == hi.second) {
                break;
            }
        }
        if (x == hi.first) {
            break;
        }
    }
}

void add_planar(Wrench& total, const Wrench& load) {
    total.fx += load.fx;
    total.fy += load.fy;
    total.mz += load.mz;
}

struct WallRun {
    std::size_t first, last, count;
    Wrench sum;
};

}  // namespace

StaticWalls::StaticWalls(const std::vector<WallCircuit>& circuits, double cell_size)
    : cell_size_(cell_size) {
    if (!std::isfinite(cell_size) || cell_size <= 0) {
        throw std::invalid_argument("Wall grid cell size must be finite and strictly positive");
    }
    for (const WallCircuit& circuit : circuits) {
        const auto begin = walls_.size();
        for (const Wall& wall : circuit.segments) {
            const RectangleBody body{wall.center, wall.length, wall.width, wall.yaw, {}, {}, 0};
            detail::validate(body);
            const auto box = bounds(body);
            const auto index = walls_.size();
            visit_cells(cell_at(box.left, box.bottom), cell_at(box.right, box.top),
                        [&](Cell cell) { grid_[cell].push_back(index); });
            walls_.push_back(body);
            bounds_.push_back(box);
        }
        if (begin != walls_.size()) {
            circuits_.push_back({begin, walls_.size(), circuit.closed});
        }
    }
}

StaticWalls::Bounds StaticWalls::bounds(const RectangleBody& body) {
    const auto corners = detail::corners(body);
    Bounds box{corners[0].x, corners[0].y, corners[0].x, corners[0].y};
    for (const Vec2 corner : corners) {
        box.left = std::min(box.left, corner.x);
        box.bottom = std::min(box.bottom, corner.y);
        box.right = std::max(box.right, corner.x);
        box.top = std::max(box.top, corner.y);
    }
    return box;
}

StaticWalls::Cell StaticWalls::cell_at(double x, double y) const {
    const auto coordinate = [this](double value) {
        const double cell = std::floor(value / cell_size_);
        const double limit = std::ldexp(1.0, 63);
        if (!(cell >= -limit && cell < limit)) {
            throw std::out_of_range("Wall grid cell coordinate exceeds signed 64-bit range");
        }
        return static_cast<std::int64_t>(cell);
    };
    return {coordinate(x), coordinate(y)};
}

std::vector<std::size_t> StaticWalls::nearby(const RectangleBody& ego) const {
    std::vector<std::size_t> candidates;
    if (grid_.empty()) {
        return candidates;
    }
    const auto box = bounds(ego);
    visit_cells(cell_at(box.left, box.bottom), cell_at(box.right, box.top), [&](Cell cell) {
        const auto found = grid_.find(cell);
        if (found != grid_.end()) {
            candidates.insert(candidates.end(), found->second.begin(), found->second.end());
        }
    });
    // Restore input order regardless of the cells that contribute candidates.
    std::sort(candidates.begin(), candidates.end());
    candidates.erase(std::unique(candidates.begin(), candidates.end()), candidates.end());
    candidates.erase(std::remove_if(candidates.begin(), candidates.end(), [&](std::size_t index) {
        const auto& wall = bounds_[index];
        return wall.left > box.right || box.left > wall.right ||
               wall.bottom > box.top || box.bottom > wall.top;
    }), candidates.end());
    return candidates;
}

Wrench evaluate_ego(const RectangleBody& ego, const std::vector<RectangleBody>& ghosts,
                    const StaticWalls& walls, const ContactProperties& p) {
    detail::validate(ego);
    detail::validate(p);
    Wrench total{};
    const auto candidates = walls.nearby(ego);
    auto next = candidates.begin();
    std::vector<WallRun> runs;
    for (const auto& circuit : walls.circuits_) {
        if (next == candidates.end()) {
            break;
        }
        runs.clear();
        for (; next != candidates.end() && *next < circuit.end; ++next) {
            const std::size_t index = *next;
            const auto load = detail::resolve_pair(ego, walls.walls_[index], p).a;
            if (load.fx == 0 && load.fy == 0) {
                continue;
            }
            if (runs.empty() || index != runs.back().last + 1) {
                runs.push_back({index, index, 1, load});
            } else {
                auto& run = runs.back();
                run.last = index;
                ++run.count;
                add_planar(run.sum, load);
            }
        }
        if (circuit.closed && runs.size() > 1 &&
            runs.front().first == circuit.begin && runs.back().last == circuit.end - 1) {
            add_planar(runs.front().sum, runs.back().sum);
            runs.front().count += runs.back().count;
            runs.pop_back();
        }
        for (const auto& run : runs) {
            const auto count = static_cast<double>(run.count);
            total.fx += run.sum.fx / count;
            total.fy += run.sum.fy / count;
            total.mz += run.sum.mz / count;
        }
    }
    for (const auto& ghost : ghosts) {
        detail::validate(ghost);
        add_planar(total, detail::resolve_pair(ego, ghost, p).a);
    }
    detail::apply_height(total, p.contact_height_offset);
    return total;
}

}  // namespace collision_engine
