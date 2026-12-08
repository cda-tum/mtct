#ifndef CDA_RAIL_SOLVER_SIMULATION_BASED_TRAINTRAJECTORY_HPP
#define CDA_RAIL_SOLVER_SIMULATION_BASED_TRAINTRAJECTORY_HPP

#include "Definitions.hpp"
#include "probleminstances/GeneralPerformanceOptimizationInstance.hpp"
#include "solver/simulation-based/RoutingSolution.hpp"
#include "solver/simulation-based/SimulationInstance.hpp"

#include <cstddef>
#include <optional>
#include <vector>

namespace cda_rail::solver::simulation_based {
/**
 * @brief The trajectory of a single train that follows its routing solution.
 *
 * First, the route is built from the entry vertex: whenever the train can
 * continue on several edges, the next switch direction selects one of them.
 * Only edges on a path to the exit vertex are considered, and no edge is used
 * twice. Missing switch directions select the first edge. If no edge is left,
 * the route ends in a dead end.
 *
 * Every scheduled stop is served at the end of the first platform after the
 * previous stop that is at least as long as the train, where a platform
 * consists of consecutive edges of the route that belong to the station. A
 * stop that cannot be served in this way is missed.
 *
 * The train enters the network at its entry time with its initial velocity,
 * and the front starts at the entry vertex. In every time step of one second,
 * the speed changes linearly towards the speed target, which the train's
 * acceleration and deceleration limit. The train brakes as late as possible so
 * that
 * - it does not exceed the speed limit of any edge that it occupies,
 * - it stands still at its next stop, where it waits for the service duration,
 *   but at least until the earliest departure,
 * - its rear passes the exit vertex with at most the exit velocity, while the
 *   speed limit of the last edge continues beyond the exit vertex, and
 * - it stops at the end of a dead end.
 *
 * If the train cannot brake in time, e.g., since it enters too fast for a stop
 * close to its entry, it is not simulated any further and hence does not leave
 * the network.
 *
 * The train leaves the network when its rear passes the exit vertex, unless its
 * last time step is reached before, see SimulationInstance::get_last_timestep.
 */
class TrainTrajectory {
  size_t                             m_train{0};
  index_vector                       m_edges;
  std::vector<double>                m_edge_starts;
  bool                               m_reaches_exit{false};
  size_t                             m_first_timestep{0};
  std::vector<double>                m_positions;
  std::vector<double>                m_speeds;
  std::vector<std::optional<double>> m_stop_positions;
  std::vector<std::optional<double>> m_arrival_times;
  std::optional<double>              m_rear_exit_time;
  double                             m_rear_exit_speed{0};

  /**
   * @brief Builds the route from the switch directions.
   *
   * @param instance The instance of the search.
   * @param switch_directions The switch directions of the train.
   * @throws cda_rail::exceptions::ConsistencyException If the train cannot
   *         enter the network.
   */
  void build_route(const SimulationInstance&  instance,
                   const std::vector<double>& switch_directions);
  /**
   * @brief Places the scheduled stops on the route.
   *
   * @param instance The instance of the search.
   */
  void plan_stops(const SimulationInstance& instance);
  /**
   * @brief Simulates the train along its route.
   *
   * @param instance The instance of the search.
   * @param v_targets The speed targets of the train.
   */
  void simulate(const SimulationInstance& instance,
                const SpeedTargets&       v_targets);

public:
  /**
   * @brief Simulates train @p tr following @p solution.
   *
   * @param instance The instance of the search.
   * @param tr The index of the train.
   * @param solution The decisions for the train.
   * @throws cda_rail::exceptions::ConsistencyException If the train cannot
   *         enter the network, i.e., no edge leaves its entry vertex on a path
   *         to its exit vertex.
   */
  TrainTrajectory(const SimulationInstance& instance, size_t tr,
                  const RoutingSolution& solution);

  /** @brief The index of the train. */
  [[nodiscard]] size_t get_train() const { return m_train; }
  /** @brief The edges of the route. */
  [[nodiscard]] const index_vector& get_edges() const { return m_edges; }
  /**
   * @brief The positions at which the edges of the route start, followed by
   *        the length of the route.
   */
  [[nodiscard]] const std::vector<double>& get_edge_starts() const {
    return m_edge_starts;
  }
  /** @brief The length of the route. */
  [[nodiscard]] double get_route_length() const { return m_edge_starts.back(); }
  /** @brief Whether the route ends at the exit vertex of the train. */
  [[nodiscard]] bool reaches_exit() const { return m_reaches_exit; }
  /** @brief The time step at which the train enters the network. */
  [[nodiscard]] size_t get_first_timestep() const { return m_first_timestep; }
  /**
   * @brief The last time step at which the train is in the network, i.e., at
   *        which its rear has not passed the exit vertex.
   */
  [[nodiscard]] size_t get_last_timestep() const {
    return m_first_timestep + m_positions.size() - 1;
  }
  /**
   * @brief The position of the front on the route at time step @p timestep.
   */
  [[nodiscard]] double get_position(size_t timestep) const {
    return m_positions.at(timestep - m_first_timestep);
  }
  /** @brief The speed at time step @p timestep. */
  [[nodiscard]] double get_speed(size_t timestep) const {
    return m_speeds.at(timestep - m_first_timestep);
  }
  /**
   * @brief The time at which the train arrives at each of its scheduled stops,
   *        or `std::nullopt` if it misses the stop.
   */
  [[nodiscard]] const std::vector<std::optional<double>>&
  get_arrival_times() const {
    return m_arrival_times;
  }
  /**
   * @brief The time at which the rear passes the exit vertex, or
   *        `std::nullopt` if the train does not leave the network.
   */
  [[nodiscard]] const std::optional<double>& get_rear_exit_time() const {
    return m_rear_exit_time;
  }
  /**
   * @brief The exit time, i.e., when the rear passes the exit vertex, but no
   *        earlier than the scheduled exit time.
   *
   * @param instance The instance of the search.
   * @return The exit time, or `std::nullopt` if the train does not leave the
   *         network.
   */
  [[nodiscard]] std::optional<double>
  get_exit_time(const SimulationInstance& instance) const;
  /** @brief The number of scheduled stops that the train misses. */
  [[nodiscard]] size_t missed_stops() const;
  /**
   * @brief How far the train is from leaving the network at the end of the
   *        simulation, relative to its route.
   *
   * @param instance The instance of the search.
   * @return 0 if the train leaves, 1 if its route ends in a dead end, and
   *         otherwise the remaining distance until its rear passes the exit
   *         vertex divided by that distance from the entry.
   */
  [[nodiscard]] double
  remaining_route_fraction(const SimulationInstance& instance) const;

  /**
   * @brief Adds the route and the trajectory of the train to @p solution.
   *
   * The samples are the time steps, the arrivals at the stops, and the time
   * at which the rear passes the exit vertex. Only informative samples are
   * added, i.e., the samples within a phase of constant speed are left out.
   *
   * @param instance The instance of the search.
   * @param solution The solution, whose instance has to be that of
   *        @p instance.
   */
  void add_to_solution(
      const SimulationInstance&                             instance,
      instances::SolGeneralPerformanceOptimizationInstance& solution) const;
};
} // namespace cda_rail::solver::simulation_based

#endif // CDA_RAIL_SOLVER_SIMULATION_BASED_TRAINTRAJECTORY_HPP
