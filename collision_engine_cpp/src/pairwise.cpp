#include "pairwise.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace collision_engine {
namespace {

double dot(Vec2 a, Vec2 b) { return a.x * b.x + a.y * b.y; }
double cross(Vec2 a, Vec2 b) { return a.x * b.y - a.y * b.x; }
Vec2 negative(Vec2 v) { return {-v.x, -v.y}; }
bool finite(Vec2 v) { return std::isfinite(v.x) && std::isfinite(v.y); }

struct BoxFrame {
    explicit BoxFrame(const RectangleBody& body)
        : forward{std::cos(body.yaw), std::sin(body.yaw)},
          left{-forward.y, forward.x},
          offset{forward.x * body.center_offset.x - forward.y * body.center_offset.y,
                 forward.y * body.center_offset.x + forward.x * body.center_offset.y},
          half_length(body.length / 2), half_width(body.width / 2) {}

    double radius(Vec2 axis) const {
        return half_length * std::abs(dot(forward, axis)) + half_width * std::abs(dot(left, axis));
    }

    std::array<Vec2, 4> local_corners() const {
        const double lx = forward.x * half_length;
        const double ly = forward.y * half_length;
        const double wx = left.x * half_width;
        const double wy = left.y * half_width;
        return {{{lx + wx, ly + wy}, {-lx + wx, -ly + wy},
                 {-lx - wx, -ly - wy}, {lx - wx, ly - wy}}};
    }

    Vec2 forward, left, offset;
    double half_length, half_width;
};

// Each of the four clipping passes can at most double the number of vertices.
struct Polygon {
    std::array<Vec2, 64> vertices;
    std::size_t size{};
};

void clip(const Polygon& input, Vec2 axis, double limit, Polygon& output) {
    output.size = 0;
    Vec2 previous = input.vertices[input.size - 1];
    double before = limit - dot(previous, axis);
    for (std::size_t i = 0; i < input.size; ++i) {
        const Vec2 current = input.vertices[i];
        const double distance = limit - dot(current, axis);
        if ((before >= 0) != (distance >= 0)) {
            const double fraction = before / (before - distance);
            output.vertices[output.size++] = {
                previous.x + fraction * (current.x - previous.x),
                previous.y + fraction * (current.y - previous.y),
            };
        }
        if (distance >= 0) {
            output.vertices[output.size++] = current;
        }
        previous = current;
        before = distance;
    }
}

std::optional<Vec2> centroid(const Polygon& polygon) {
    // Triangulate relative to the first vertex to retain accuracy for thin intersections.
    const Vec2 origin = polygon.vertices[0];
    Vec2 previous{polygon.vertices[1].x - origin.x, polygon.vertices[1].y - origin.y};
    double area_twice = 0;
    Vec2 moment{};
    for (std::size_t i = 2; i < polygon.size; ++i) {
        const Vec2 current{polygon.vertices[i].x - origin.x, polygon.vertices[i].y - origin.y};
        const double weight = cross(previous, current);
        area_twice += weight;
        moment.x += weight * (previous.x + current.x);
        moment.y += weight * (previous.y + current.y);
        previous = current;
    }
    if (area_twice == 0) {
        return std::nullopt;
    }
    return Vec2{origin.x + moment.x / (3 * area_twice),
                origin.y + moment.y / (3 * area_twice)};
}

std::optional<Contact> find_contact(const RectangleBody& a, const RectangleBody& b) {
    const BoxFrame frame_a(a), frame_b(b);
    const Vec2 delta{
        b.center_of_mass.x - a.center_of_mass.x + (frame_b.offset.x - frame_a.offset.x),
        b.center_of_mass.y - a.center_of_mass.y + (frame_b.offset.y - frame_a.offset.y),
    };
    double penetration = std::numeric_limits<double>::infinity();
    Vec2 normal = frame_a.forward;
    for (const Vec2 axis : {frame_a.forward, frame_a.left, frame_b.forward, frame_b.left}) {
        const double separation = dot(delta, axis);
        const double depth = frame_a.radius(axis) + frame_b.radius(axis) - std::abs(separation);
        if (depth <= 0) {
            return std::nullopt;
        }
        // Keep the first axis on ties. The radius sum also handles containment.
        if (depth < penetration) {
            penetration = depth;
            normal = separation >= 0 ? axis : negative(axis);
        }
    }

    // Work in world axes translated to A's box center.
    Polygon polygon, scratch;
    const auto corners = frame_a.local_corners();
    std::copy(corners.begin(), corners.end(), polygon.vertices.begin());
    polygon.size = corners.size();
    for (const auto& face : {std::pair{frame_b.forward, frame_b.half_length},
                             std::pair{frame_b.left, frame_b.half_width}}) {
        const double projection = dot(delta, face.first);
        clip(polygon, face.first, face.second + projection, scratch);
        if (scratch.size < 3) {
            return std::nullopt;
        }
        clip(scratch, negative(face.first), face.second - projection, polygon);
        if (polygon.size < 3) {
            return std::nullopt;
        }
    }
    const auto center = centroid(polygon);
    if (!center) {
        return std::nullopt;
    }
    return Contact{normal, penetration,
                   {a.center_of_mass.x + (frame_a.offset.x + center->x),
                    a.center_of_mass.y + (frame_a.offset.y + center->y)}};
}

Vec2 contact_velocity(const RectangleBody& body, Vec2 lever) {
    return {body.velocity.x - body.yaw_rate * lever.y, body.velocity.y + body.yaw_rate * lever.x};
}

}  // namespace

namespace detail {

void validate(const RectangleBody& body) {
    if (!std::isfinite(body.length) || !std::isfinite(body.width) || body.length <= 0 || body.width <= 0 ||
        !finite(body.center_of_mass) || !finite(body.center_offset) || !finite(body.velocity) ||
        !std::isfinite(body.yaw) || !std::isfinite(body.yaw_rate)) {
        throw std::invalid_argument("Rectangle inputs must be finite and dimensions strictly positive");
    }
}

void validate(const ContactProperties& p) {
    if (!std::isfinite(p.stiffness) || p.stiffness < 0 ||
        !std::isfinite(p.damping) || p.damping < 0 ||
        !std::isfinite(p.friction_coefficient) || p.friction_coefficient < 0 ||
        !std::isfinite(p.friction_velocity_epsilon) || p.friction_velocity_epsilon <= 0 ||
        !std::isfinite(p.contact_height_offset)) {
        throw std::invalid_argument("Invalid contact properties");
    }
}

std::array<Vec2, 4> corners(const RectangleBody& body) {
    const BoxFrame frame(body);
    const double x = body.center_of_mass.x + frame.forward.x * body.center_offset.x
                   - frame.forward.y * body.center_offset.y;
    const double y = body.center_of_mass.y + frame.forward.y * body.center_offset.x
                   + frame.forward.x * body.center_offset.y;
    auto vertices = frame.local_corners();
    for (Vec2& vertex : vertices) {
        vertex.x = x + vertex.x;
        vertex.y = y + vertex.y;
    }
    return vertices;
}

void apply_height(Wrench& wrench, double height) {
    wrench.mx = -height * wrench.fy;
    wrench.my = height * wrench.fx;
}

PairResult resolve_pair(const RectangleBody& a, const RectangleBody& b, const ContactProperties& p) {
    PairResult result{};
    result.contact = find_contact(a, b);
    if (!result.contact) {
        return result;
    }
    const Contact& contact = *result.contact;
    const Vec2 r_a{contact.point.x - a.center_of_mass.x, contact.point.y - a.center_of_mass.y};
    const Vec2 r_b{contact.point.x - b.center_of_mass.x, contact.point.y - b.center_of_mass.y};
    const Vec2 v_a = contact_velocity(a, r_a);
    const Vec2 v_b = contact_velocity(b, r_b);
    const Vec2 relative{v_b.x - v_a.x, v_b.y - v_a.y};
    const double normal_force = std::max(0.0, p.stiffness * contact.penetration
                                             - p.damping * dot(relative, contact.normal));
    Vec2 force_b{normal_force * contact.normal.x, normal_force * contact.normal.y};
    if (normal_force != 0 && p.friction_coefficient != 0) {
        const Vec2 tangent{-contact.normal.y, contact.normal.x};
        const double friction = -p.friction_coefficient * normal_force *
                                std::tanh(dot(relative, tangent) / p.friction_velocity_epsilon);
        force_b.x += friction * tangent.x;
        force_b.y += friction * tangent.y;
    }
    const Vec2 force_a = negative(force_b);
    result.a.fx = force_a.x;
    result.a.fy = force_a.y;
    result.a.mz = cross(r_a, force_a);
    result.b.fx = force_b.x;
    result.b.fy = force_b.y;
    result.b.mz = cross(r_b, force_b);
    return result;
}

}  // namespace detail

std::optional<Contact> detect_contact(const RectangleBody& a, const RectangleBody& b) {
    detail::validate(a);
    detail::validate(b);
    return find_contact(a, b);
}

PairResult resolve_collision(const RectangleBody& a, const RectangleBody& b, const ContactProperties& p) {
    detail::validate(a);
    detail::validate(b);
    detail::validate(p);
    auto result = detail::resolve_pair(a, b, p);
    detail::apply_height(result.a, p.contact_height_offset);
    detail::apply_height(result.b, p.contact_height_offset);
    return result;
}

}  // namespace collision_engine
