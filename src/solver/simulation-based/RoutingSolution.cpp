#include "solver/simulation-based/RoutingSolution.hpp"

#include "CustomExceptions.hpp"
#include "solver/simulation-based/SimulationInstance.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <functional>
#include <map>
#include <utility>
#include <vector>

namespace {
// A uniform random integer in [first, last].
size_t uniform_index(size_t first, size_t last,
                     const std::function<double()>& rnd01) {
  const auto n = last - first + 1;
  return first + std::min(static_cast<size_t>(
                              std::floor(rnd01() * static_cast<double>(n))),
                          n - 1);
}
} // namespace

double cda_rail::solver::simulation_based::SpeedTargets::find_target_speed(
    size_t timestep) const {
  if (targets.empty()) {
    throw exceptions::ConsistencyException("There are no speed targets.");
  }
  auto it = targets.upper_bound(timestep);
  if (it != targets.begin()) {
    --it;
  }
  return it->second;
}

cda_rail::solver::simulation_based::RoutingSolution
cda_rail::solver::simulation_based::random_routing_solution(
    const SimulationInstance& instance, size_t tr,
    const std::function<double()>& rnd01) {
  const auto first_step = instance.get_entry_timestep(tr);
  const auto last_step  = instance.get_last_timestep(tr);
  const auto max_speed  = instance.get_instance()
                              .get_const_train_list()
                              .get_train(tr)
                              .get_max_speed();

  RoutingSolution solution;
  solution.switch_directions.reserve(instance.get_n_switch_vars());
  for (size_t i = 0; i < instance.get_n_switch_vars(); ++i) {
    solution.switch_directions.emplace_back(rnd01());
  }

  const auto n_targets = uniform_index(1, last_step - first_step + 1, rnd01);
  for (size_t i = 0; i < n_targets; ++i) {
    solution.v_targets.targets.insert_or_assign(
        uniform_index(first_step, last_step, rnd01), rnd01() * max_speed);
  }
  return solution;
}

void cda_rail::solver::simulation_based::RoutingSolutionSet::perturb(
    const SimulationInstance& instance, double fraction,
    const std::function<double()>& rnd01) {
  for (size_t tr = 0; tr < solutions.size(); ++tr) {
    auto&      solution = solutions.at(tr);
    const auto first_step =
        static_cast<double>(instance.get_entry_timestep(tr));
    const auto last_step = instance.get_last_timestep(tr);
    const auto max_timestep_perturbation =
        std::ceil(fraction * (static_cast<double>(last_step) - first_step));
    const auto max_speed              = instance.get_instance()
                                            .get_const_train_list()
                                            .get_train(tr)
                                            .get_max_speed();
    const auto max_speed_perturbation = fraction * 2 * max_speed;

    SpeedTargets new_targets;
    for (const auto& [timestep, speed] : solution.v_targets.targets) {
      const auto new_timestep = std::clamp(
          std::round(static_cast<double>(timestep) +
                     (((2 * rnd01()) - 1) * max_timestep_perturbation)),
          first_step, static_cast<double>(last_step));
      new_targets.targets.insert_or_assign(
          static_cast<size_t>(new_timestep),
          std::clamp(speed + (((2 * rnd01()) - 1) * max_speed_perturbation),
                     0.0, max_speed));
    }
    solution.v_targets = std::move(new_targets);

    for (auto& direction : solution.switch_directions) {
      direction =
          std::clamp(direction + (((2 * rnd01()) - 1) * fraction), 0.0, 1.0);
    }
  }
}

cda_rail::solver::simulation_based::RoutingSolutionSet
cda_rail::solver::simulation_based::random_routing_solution_set(
    const SimulationInstance& instance, const std::function<double()>& rnd01) {
  RoutingSolutionSet solution_set;
  const auto n_trains = instance.get_instance().get_const_train_list().size();
  solution_set.solutions.reserve(n_trains);
  for (size_t tr = 0; tr < n_trains; ++tr) {
    solution_set.solutions.emplace_back(
        random_routing_solution(instance, tr, rnd01));
  }
  return solution_set;
}
