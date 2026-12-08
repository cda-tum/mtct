#ifndef CDA_RAIL_SOLVER_SIMULATION_BASED_SIMULATIONINSTANCE_HPP
#define CDA_RAIL_SOLVER_SIMULATION_BASED_SIMULATIONINSTANCE_HPP

#include "Definitions.hpp"
#include "probleminstances/GeneralPerformanceOptimizationInstance.hpp"

#include <cstddef>
#include <functional>
#include <optional>
#include <vector>

namespace cda_rail::solver::simulation_based {
/**
 * @brief A moving block instance together with what the simulation-based
 *        search precomputes for it.
 *
 * The simulation runs in time steps of one second, starting at time step 0.
 * Hence, every train has to enter at an integral time. As in the moving block
 * MIP, every train has to leave the network at most the maximal exit delay
 * after its scheduled exit time. It is simulated until this deadline, rounded
 * down to a time step, and does not leave the network if it has not left by
 * then.
 *
 * The referenced instance has to outlive this object.
 */
class SimulationInstance {
  std::reference_wrapper<
      const instances::GeneralPerformanceOptimizationInstance>
                                     m_instance;
  std::vector<size_t>                m_last_timesteps;
  std::vector<double>                m_latest_exit_times;
  size_t                             m_n_switch_vars{0};
  std::vector<index_set>             m_usable_edges;
  std::vector<std::optional<size_t>> m_section_of_edge;
  std::vector<size_t>                m_track_of_edge;
  double                             m_objective_upper_bound{0};

public:
  /**
   * @brief Precomputes the data of the search for @p instance.
   *
   * @param instance The moving block instance, which has to outlive this
   *        object.
   * @param max_exit_delay Time in seconds after its scheduled exit time by
   *        which every train has to leave the network.
   * @throws cda_rail::exceptions::InvalidInputException If @p max_exit_delay is
   *         negative, a train enters at a time that is not integral or faster
   *         than its maximal speed, or reverse edges differ in length.
   */
  SimulationInstance(
      const instances::GeneralPerformanceOptimizationInstance& instance,
      double                                                   max_exit_delay);

  /** @brief The moving block instance. */
  [[nodiscard]] const instances::GeneralPerformanceOptimizationInstance&
  get_instance() const {
    return m_instance.get();
  }
  /**
   * @brief The last time step up to which train @p tr is simulated, i.e., its
   *        deadline rounded down.
   */
  [[nodiscard]] size_t get_last_timestep(size_t tr) const {
    return m_last_timesteps.at(tr);
  }
  /**
   * @brief The latest time at which train @p tr can leave the network, i.e.,
   *        its last time step or its scheduled exit time if this is later,
   *        see TrainTrajectory::get_exit_time.
   */
  [[nodiscard]] double get_latest_exit_time(size_t tr) const {
    return m_latest_exit_times.at(tr);
  }
  /** @brief The time step at which train @p tr enters the network. */
  [[nodiscard]] size_t get_entry_timestep(size_t tr) const;
  /**
   * @brief The number of switch directions of a train, which is the number of
   *        edges, since a route uses every edge at most once.
   */
  [[nodiscard]] size_t get_n_switch_vars() const { return m_n_switch_vars; }
  /**
   * @brief The edges that train @p tr can use, i.e., that lie on a path from
   *        its entry to its exit vertex.
   */
  [[nodiscard]] const index_set& get_usable_edges(size_t tr) const {
    return m_usable_edges.at(tr);
  }
  /**
   * @brief The unbreakable section that edge @p e belongs to, if any, as an
   *        index into Network::unbreakable_sections.
   */
  [[nodiscard]] std::optional<size_t> get_section_of_edge(size_t e) const {
    return m_section_of_edge.at(e);
  }
  /**
   * @brief The track of edge @p e, i.e., the smaller index of @p e and its
   *        reverse edge, which describe the same piece of track.
   */
  [[nodiscard]] size_t get_track_of_edge(size_t e) const {
    return m_track_of_edge.at(e);
  }
  /**
   * @brief An upper bound on the objective of any solution, namely its value
   *        if every train leaves at its latest exit time and serves every stop
   *        at its last time step.
   */
  [[nodiscard]] double get_objective_upper_bound() const {
    return m_objective_upper_bound;
  }
};
} // namespace cda_rail::solver::simulation_based

#endif // CDA_RAIL_SOLVER_SIMULATION_BASED_SIMULATIONINSTANCE_HPP
