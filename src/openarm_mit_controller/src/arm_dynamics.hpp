// Copyright 2026 linge
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <kdl/chaindynparam.hpp>

namespace openarm_mit_controller {

struct ArmDynamics {
  explicit ArmDynamics(const KDL::Chain& model)
      : chain(model), solver(chain, KDL::Vector(0, 0, -9.81)), mass(model.getNrOfJoints()) {}

  void compute(bool use_gravity, bool use_coriolis, bool use_inertia) {
    if (use_gravity) solver.JntToGravity(position, gravity);
    if (use_coriolis) solver.JntToCoriolis(position, velocity, coriolis);
    if (use_inertia) solver.JntToMass(position, mass);
  }

  KDL::Chain chain;
  KDL::ChainDynParam solver;
  KDL::JntArray position{chain.getNrOfJoints()}, velocity{chain.getNrOfJoints()};
  KDL::JntArray gravity{chain.getNrOfJoints()}, coriolis{chain.getNrOfJoints()};
  KDL::JntSpaceInertiaMatrix mass;
};

}  // namespace openarm_mit_controller
