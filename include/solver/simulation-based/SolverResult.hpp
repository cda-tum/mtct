#ifndef CDA_RAIL_SOLVER_SIMULATION_BASED_SOLVERRESULT_HPP
#define CDA_RAIL_SOLVER_SIMULATION_BASED_SOLVERRESULT_HPP

#include "solver/simulation-based/RoutingSolution.hpp"
#include "solver/simulation-based/SimulationInstance.hpp"
#include "solver/simulation-based/TrainTrajectory.hpp"
#include "solver/simulation-based/TrainTrajectorySet.hpp"

#include <cstddef>
#include <vector>

namespace cda_rail::solver::simulation_based {
/**
 * @brief How good the trajectories of a SolverResult are.
 *
 * The objective is that of the instance, where a train that does not leave
 * the network leaves at its latest exit time, see
 * SimulationInstance::get_latest_exit_time, and a missed stop is served at its
 * last time step, see SimulationInstance::get_last_timestep. The trains
 * without a trajectory are not delayed.
 *
 * The penalty sums up the conflicts between the trains, one plus the remaining
 * route fraction for every train that does not leave, see
 * TrainTrajectory::remaining_route_fraction, and the number of missed stops.
 * The trajectories are feasible if and only if the penalty is zero. Since
 * every nonzero penalty is at least one and the penalty weight exceeds the
 * objective of every solution, a feasible solution always has a lower score
 * than an infeasible one.
 */
struct ScoreSet {
  double              objective{0};
  size_t              collision_score{0};
  std::vector<double> destination_scores;
  std::vector<size_t> stop_scores;
  double              penalty_weight{1};

  /** @brief The sum of all penalties. */
  [[nodiscard]] double get_penalty() const;
  /** @brief Whether the trajectories are feasible. */
  [[nodiscard]] bool is_feasible() const { return get_penalty() == 0; }
  /**
   * @brief The score to minimize, i.e., the objective plus the weighted
   *        penalty.
   */
  [[nodiscard]] double get_score() const {
    return objective + (penalty_weight * get_penalty());
  }
};

/**
 * @brief Evaluates the objective and the penalties of trajectories.
 *
 * @param instance The instance of the search.
 * @param trajectories The trajectories to evaluate.
 * @return The scores of @p trajectories.
 */
[[nodiscard]] ScoreSet compute_scores(const SimulationInstance& instance,
                                      const TrainTrajectorySet& trajectories);

/** @brief Routing solutions together with their trajectories and scores. */
class SolverResult {
  RoutingSolutionSet m_solutions;
  TrainTrajectorySet m_trajectories;
  ScoreSet           m_scores;

public:
  /**
   * @brief A result in which no train has a routing solution yet.
   *
   * @param instance The instance of the search.
   */
  explicit SolverResult(const SimulationInstance& instance);
  /**
   * @brief Simulates and evaluates routing solutions.
   *
   * @param instance The instance of the search.
   * @param solutions The routing solutions of all trains.
   */
  SolverResult(const SimulationInstance& instance,
               RoutingSolutionSet        solutions);

  /**
   * @brief Sets the routing solution of a train, together with its
   *        trajectory, and evaluates the result again.
   *
   * @param instance The instance of the search.
   * @param tr The index of the train.
   * @param solution The routing solution of the train.
   * @param trajectory The trajectory that @p solution results in.
   */
  void insert_or_assign(const SimulationInstance& instance, size_t tr,
                        RoutingSolution solution, TrainTrajectory trajectory);

  /** @brief The routing solutions. */
  [[nodiscard]] const RoutingSolutionSet& get_solutions() const {
    return m_solutions;
  }
  /** @brief The trajectories of the routing solutions. */
  [[nodiscard]] const TrainTrajectorySet& get_trajectories() const {
    return m_trajectories;
  }
  /** @brief The scores of the trajectories. */
  [[nodiscard]] const ScoreSet& get_score_set() const { return m_scores; }
};
} // namespace cda_rail::solver::simulation_based

#endif // CDA_RAIL_SOLVER_SIMULATION_BASED_SOLVERRESULT_HPP
