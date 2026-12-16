#ifndef COLLISION_ENGINE_HPP
#define COLLISION_ENGINE_HPP

#include <cstdint>
#include <map>
#include <optional>
#include <utility>
#include <vector>

namespace collision_engine {

struct Vec2 {
    double x{};
    double y{};
};

struct RectangleBody {
    Vec2 center_of_mass;  // World XY [m].
    double length{};     // Along body +X [m].
    double width{};      // Along body +Y [m].
    double yaw{};        // Counterclockwise from world +X [rad].
    Vec2 center_offset;  // CoM to box center in body axes [m].
    Vec2 velocity;       // World XY velocity at the CoM [m/s].
    double yaw_rate{};   // About world +Z [rad/s].
};

struct ContactProperties {
    double stiffness{1e6};                   // N/m.
    double damping{1e4};                     // N s/m.
    double friction_coefficient{0.0};        // Dimensionless.
    double friction_velocity_epsilon{0.1};  // m/s, strictly positive.
    double contact_height_offset{0.0};      // World +Z from the CoM [m].
};

struct Wrench {
    double fx{}, fy{}, fz{};  // World [N].
    double mx{}, my{}, mz{};  // World, about the body's CoM [N m].
};

struct Contact {
    Vec2 normal;           // World XY unit normal from A to B.
    double penetration{};  // Positive depth [m].
    Vec2 point;            // World XY overlap centroid [m].
};

struct PairResult {
    Wrench a;
    Wrench b;
    std::optional<Contact> contact;
};

// Exact touching produces no contact. Invalid inputs throw std::invalid_argument.
std::optional<Contact> detect_contact(const RectangleBody& a, const RectangleBody& b);
PairResult resolve_collision(const RectangleBody& a, const RectangleBody& b,
                             const ContactProperties& properties = {});

struct Wall {
    Vec2 center;     // World geometric center [m].
    double length{};
    double width{};
    double yaw{};
};

struct WallCircuit {
    std::vector<Wall> segments;  // In boundary order. Separate independent walls into separate circuits.
    bool closed{true};           // Whether first and last segments are adjacent.
};

// Owns a read-only index of already constructed wall rectangles. Reuse across steps.
class StaticWalls {
public:
    explicit StaticWalls(const std::vector<WallCircuit>& circuits = {}, double cell_size = 5.0);

private:
    struct Bounds {
        double left, bottom, right, top;
    };
    struct Circuit {
        std::size_t begin, end;
        bool closed;
    };
    using Cell = std::pair<std::int64_t, std::int64_t>;

    static Bounds bounds(const RectangleBody& body);
    Cell cell_at(double x, double y) const;
    std::vector<std::size_t> nearby(const RectangleBody& ego) const;

    double cell_size_;
    std::vector<RectangleBody> walls_;
    std::vector<Bounds> bounds_;
    std::vector<Circuit> circuits_;
    std::map<Cell, std::vector<std::size_t>> grid_;

    friend Wrench evaluate_ego(const RectangleBody&, const std::vector<RectangleBody>&,
                               const StaticWalls&, const ContactProperties&);
};

// Average each consecutive group of loaded wall segments, then sum groups and ghosts.
// The returned wrench acts on ego only, about its CoM.
Wrench evaluate_ego(const RectangleBody& ego, const std::vector<RectangleBody>& ghosts,
                    const StaticWalls& walls, const ContactProperties& properties = {});

}  // namespace collision_engine

#endif
