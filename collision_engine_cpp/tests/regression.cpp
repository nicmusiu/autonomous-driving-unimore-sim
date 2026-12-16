#include "collision_engine.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>

using namespace collision_engine;

namespace {

constexpr double absolute_tolerance = 1e-8;
constexpr double relative_tolerance = 1e-11;

void near(double actual, double expected, const std::string& field) {
    const double limit = absolute_tolerance +
                         relative_tolerance * std::max(std::abs(actual), std::abs(expected));
    if (!std::isfinite(actual) || !std::isfinite(expected) || std::abs(actual - expected) > limit) {
        std::ostringstream message;
        message << std::setprecision(17) << field << ": actual " << actual
                << ", expected " << expected << ", tolerance " << limit;
        throw std::runtime_error(message.str());
    }
}

void check_wrench(const Wrench& actual, const Wrench& expected, const std::string& name) {
    near(actual.fx, expected.fx, name + ".fx");
    near(actual.fy, expected.fy, name + ".fy");
    near(actual.fz, expected.fz, name + ".fz");
    near(actual.mx, expected.mx, name + ".mx");
    near(actual.my, expected.my, name + ".my");
    near(actual.mz, expected.mz, name + ".mz");
}

RectangleBody read_body(std::istream& in) {
    RectangleBody b;
    in >> b.center_of_mass.x >> b.center_of_mass.y >> b.length >> b.width >> b.yaw
       >> b.center_offset.x >> b.center_offset.y >> b.velocity.x >> b.velocity.y >> b.yaw_rate;
    return b;
}

Wrench read_wrench(std::istream& in) {
    Wrench w;
    in >> w.fx >> w.fy >> w.fz >> w.mx >> w.my >> w.mz;
    return w;
}

void check_contact(const std::optional<Contact>& contact, bool present, const Contact& expected,
                   const std::string& name) {
    if (contact.has_value() != present) {
        throw std::runtime_error(name + ": contact presence differs");
    }
    if (contact) {
        near(contact->normal.x, expected.normal.x, name + ".normal.x");
        near(contact->normal.y, expected.normal.y, name + ".normal.y");
        near(contact->penetration, expected.penetration, name + ".penetration");
        near(contact->point.x, expected.point.x, name + ".point.x");
        near(contact->point.y, expected.point.y, name + ".point.y");
    }
}

void check_pair(std::istream& in, const ContactProperties& p, const std::string& name) {
    const auto a = read_body(in);
    const auto b = read_body(in);
    bool present{};
    Contact contact;
    in >> present >> contact.normal.x >> contact.normal.y >> contact.penetration
       >> contact.point.x >> contact.point.y;
    const auto expected_a = read_wrench(in);
    const auto expected_b = read_wrench(in);
    if (!in) {
        throw std::runtime_error(name + ": invalid pair fixture");
    }
    const auto result = resolve_collision(a, b, p);
    check_contact(result.contact, present, contact, name);
    check_contact(detect_contact(a, b), present, contact, name + ".detection_only");
    check_wrench(result.a, expected_a, name + ".a");
    check_wrench(result.b, expected_b, name + ".b");
    near(result.a.fx + result.b.fx, 0, name + ".action_reaction_x");
    near(result.a.fy + result.b.fy, 0, name + ".action_reaction_y");
}

void check_scenario(std::istream& in, const ContactProperties& p, const std::string& name) {
    double cell_size{};
    in >> cell_size;
    const auto ego = read_body(in);
    std::size_t ghost_count{}, circuit_count{};
    in >> ghost_count >> circuit_count;
    const auto expected = read_wrench(in);
    std::vector<RectangleBody> ghosts;
    for (std::size_t i = 0; i < ghost_count; ++i) {
        ghosts.push_back(read_body(in));
    }
    std::vector<WallCircuit> circuits(circuit_count);
    for (auto& circuit : circuits) {
        std::size_t count{};
        in >> circuit.closed >> count;
        circuit.segments.resize(count);
        for (auto& wall : circuit.segments) {
            in >> wall.center.x >> wall.center.y >> wall.length >> wall.width >> wall.yaw;
        }
    }
    if (!in) {
        throw std::runtime_error(name + ": invalid scenario fixture");
    }
    const StaticWalls walls(circuits, cell_size);
    check_wrench(evaluate_ego(ego, ghosts, walls, p), expected, name);
    // Evaluate again with the same index to detect accidental state retention.
    check_wrench(evaluate_ego(ego, ghosts, walls, p), expected, name + ".reused_index");
}

template<class Action>
void expect_invalid(Action action) {
    try {
        action();
    } catch (const std::invalid_argument&) {
        return;
    }
    throw std::runtime_error("Expected std::invalid_argument");
}

void check_validation() {
    RectangleBody body{{0, 0}, 4, 2, 0, {}, {}, 0};
    RectangleBody invalid = body;
    invalid.yaw_rate = std::numeric_limits<double>::quiet_NaN();
    expect_invalid([&] { (void)detect_contact(body, invalid); });
    ContactProperties p;
    p.friction_velocity_epsilon = 0;
    expect_invalid([&] { (void)resolve_collision(body, body, p); });
    expect_invalid([&] { (void)evaluate_ego(body, {invalid}, StaticWalls{}); });
    expect_invalid([] { (void)StaticWalls({}, 0); });
}

}  // namespace

int main(int argc, char** argv) {
    try {
        if (argc != 2) {
            throw std::runtime_error("Expected path to the Python reference dataset");
        }
        std::ifstream fixtures(argv[1]);
        if (!fixtures) {
            throw std::runtime_error("Cannot open reference dataset");
        }
        std::size_t pairs = 0, scenarios = 0;
        std::string kind, name;
        while (fixtures >> kind) {
            ContactProperties p;
            fixtures >> name >> p.stiffness >> p.damping >> p.friction_coefficient
                     >> p.friction_velocity_epsilon >> p.contact_height_offset;
            if (kind == "PAIR") {
                check_pair(fixtures, p, name);
                ++pairs;
            } else if (kind == "SCENE") {
                check_scenario(fixtures, p, name);
                ++scenarios;
            } else {
                throw std::runtime_error("Unknown fixture type: " + kind);
            }
        }
        if (pairs == 0 || scenarios == 0) {
            throw std::runtime_error("Reference dataset must contain pair and scenario cases");
        }
        check_validation();
        std::cout << pairs << " pairwise and " << scenarios << " scenario cases passed\n";
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
