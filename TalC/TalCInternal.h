// TalC/TalCInternal.h - what the C API translation units share. Not installed.
#pragma once
#include "talos.h"
#include "../Tal/Physics/PhysicsSystem.h"
#include "../Tal/Physics/Constraints/Constraint.h"
#include <vector>

namespace talc {

Talos::PhysicsSystem &System(tal_world *inWorld);
// References the world holds for constraints created through the C API.
std::vector<Talos::Ref<Talos::Constraint>> &OwnedConstraints(tal_world *inWorld);
// False (and reported) for a null world or during tal_world_step().
bool CanMutate(tal_world *inWorld, const char *inFunction);
Talos::Body *FindBody(tal_world *inWorld, tal_body_id inBody, const char *inFunction);
void Report(const char *inMessage);

} // namespace talc
