#ifndef CDA_RAIL_SOLVER_SIMULATION_BASED_TRAINTRAJECTORYSET_HPP
#define CDA_RAIL_SOLVER_SIMULATION_BASED_TRAINTRAJECTORYSET_HPP

#include "solver/simulation-based/RoutingSolution.hpp"
#include "solver/simulation-based/SimulationInstance.hpp"
#include "solver/simulation-based/TrainTrajectory.hpp"

#include <cstddef>
#include <optional>
#include <vector>

namespace cda_rail::solver::simulation_based {
/**
 * @brief The trajectories of the trains, indexed by train.
 *
 * A train might not have a trajectory yet, e.g., during the greedy
 * construction, see RoutingSolver::greedy_solution.
 */
class TrainTrajectorySet {
  std::vector<std::optional<TrainTrajectory>> m_trajectories;

public:
  /** @brief A set without trajectories for @p n_trains trains. */
  explicit TrainTrajectorySet(size_t n_trains) : m_trajectories(n_trains) {}
  /**
   * @brief Simulates every train following its routing solution.
   *
   * @param instance The instance of the search.
   * @param solution_set The decisions for all trains.
   */
  TrainTrajectorySet(const SimulationInstance& instance,
                     const RoutingSolutionSet& solution_set);

  /** @brief Sets the trajectory of the train of @p trajectory. */
  void insert_or_assign(TrainTrajectory trajectory);

  /** @brief The trajectory of train @p tr, if any. */
  [[nodiscard]] const std::optional<TrainTrajectory>&
  get_trajectory(size_t tr) const {
    return m_trajectories.at(tr);
  }
  /** @brief The number of trains. */
  [[nodiscard]] size_t size() const { return m_trajectories.size(); }
};

/**
 * @brief The number of conflicts between the trajectories.
 *
 * At every time step, every train reserves the part of its route from its
 * rear to the end of its braking distance, until the next time step. The rear
 * and the braking distance do not count outside of the network. Under moving
 * block, two trains conflict at a time step if
 * - their reserved parts overlap on the same track, which an edge and its
 *   reverse edge describe,
 * - they both reserve a part of the same unbreakable section, or
 * - one of them enters at a vertex, or reserves beyond the vertex at which it
 *   leaves the network, while the other one blocks this vertex. A train blocks
 *   its entry vertex from its entry time for the headway of the vertex. It
 *   blocks its exit vertex from when its rear passes it until the headway of
 *   the vertex has passed after its exit time.
 *
 * Every pair of trains is counted once for every edge, section, or vertex on
 * which they conflict at a time step.
 *
 * @param instance The instance of the search.
 * @param trajectories The trajectories to check.
 * @return The number of conflicts.
 */
[[nodiscard]] size_t collision_penalty(const SimulationInstance& instance,
                                       const TrainTrajectorySet& trajectories);
} // namespace cda_rail::solver::simulation_based

#endif // CDA_RAIL_SOLVER_SIMULATION_BASED_TRAINTRAJECTORYSET_HPP
