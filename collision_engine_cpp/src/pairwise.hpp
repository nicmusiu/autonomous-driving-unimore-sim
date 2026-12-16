#ifndef COLLISION_ENGINE_PAIRWISE_HPP
#define COLLISION_ENGINE_PAIRWISE_HPP

#include "collision_engine.hpp"

#include <array>

namespace collision_engine::detail {

void validate(const RectangleBody& body);
void validate(const ContactProperties& properties);
std::array<Vec2, 4> corners(const RectangleBody& body);
void apply_height(Wrench& wrench, double height);
PairResult resolve_pair(const RectangleBody& a, const RectangleBody& b,
                        const ContactProperties& properties);

}  // namespace collision_engine::detail

#endif
