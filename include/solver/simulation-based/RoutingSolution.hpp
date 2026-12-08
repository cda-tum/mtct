#ifndef CDA_RAIL_SOLVER_SIMULATION_BASED_ROUTINGSOLUTION_HPP
#define CDA_RAIL_SOLVER_SIMULATION_BASED_ROUTINGSOLUTION_HPP

#include "solver/simulation-based/SimulationInstance.hpp"

#include <cstddef>
#include <functional>
#include <map>
#include <vector>

namespace cda_rail::solver::simulation_based {
/**
 * @brief Speeds that a train accelerates or brakes towards.
 *
 * Every target maps a time step to a speed, which holds until the time step of
 * the next target. The first target also holds before its time step.
 */
struct SpeedTargets {
  std::map<size_t, double> targets;

  /**
   * @brief The target speed at a time step.
   *
   * @param timestep The time step.
   * @return The speed of the last target at or before @p timestep, or of the
   *         first target if there is none.
   * @throws cda_rail::exceptions::ConsistencyException If there are no
   *         targets.
   */
  [[nodiscard]] double find_target_speed(size_t timestep) const;
};

/**
 * @brief The decisions of the simulation-based search for one train.
 *
 * The train accelerates or brakes towards its speed targets as far as its
 * route, its stops, and its exit allow, see TrainTrajectory. Whenever it can
 * continue on several edges, the next switch direction in [0, 1] selects one
 * of them, i.e., the i-th choice uses the i-th direction.
 */
struct RoutingSolution {
  SpeedTargets        v_targets;
  std::vector<double> switch_directions;
};

/**
 * @brief Draws a random routing solution for train @p tr.
 *
 * Every switch direction is uniform in [0, 1]. A uniform number of speed
 * targets between one and the number of time steps in which the train can be
 * in the network is drawn, each with a uniform time step in this range and a
 * uniform speed up to the maximal speed of the train. Targets at the same time
 * step replace each other.
 *
 * @param instance The instance of the search.
 * @param tr The index of the train.
 * @param rnd01 Returns uniform random numbers in [0, 1].
 * @return The decisions for the train.
 */
[[nodiscard]] RoutingSolution
random_routing_solution(const SimulationInstance& instance, size_t tr,
                        const std::function<double()>& rnd01);

/** @brief The routing solutions of all trains, indexed by train. */
struct RoutingSolutionSet {
  std::vector<RoutingSolution> solutions;

  /**
   * @brief Shifts every decision randomly by up to @p fraction of its range.
   *
   * Every speed target moves by up to @p fraction of the number of time steps
   * and its speed by up to twice @p fraction of the maximal speed of the
   * train. Every switch direction moves by up to @p fraction. All values are
   * clamped to their ranges.
   *
   * @param instance The instance of the search.
   * @param fraction The maximal shift relative to the ranges.
   * @param rnd01 Returns uniform random numbers in [0, 1].
   */
  void perturb(const SimulationInstance& instance, double fraction,
               const std::function<double()>& rnd01);
};

/**
 * @brief Draws a random routing solution for every train, see
 *        random_routing_solution.
 *
 * @param instance The instance of the search.
 * @param rnd01 Returns uniform random numbers in [0, 1].
 * @return The decisions for all trains.
 */
[[nodiscard]] RoutingSolutionSet
random_routing_solution_set(const SimulationInstance&      instance,
                            const std::function<double()>& rnd01);
} // namespace cda_rail::solver::simulation_based

#endif // CDA_RAIL_SOLVER_SIMULATION_BASED_ROUTINGSOLUTION_HPP
