#ifndef CDA_RAIL_SIMULATOR_GREEDYSIMULATOR_HPP
#define CDA_RAIL_SIMULATOR_GREEDYSIMULATOR_HPP

#include "Definitions.hpp"
#include "datastructure/Train.hpp"
#include "probleminstances/GeneralPerformanceOptimizationInstance.hpp"
#include "simulator/GeneralSimulator.hpp"

// NOLINTNEXTLINE(misc-include-cleaner)
#include "gtest/gtest_prod.h"
#include <cstddef>
#include <cstdint>
#include <functional>
#include <optional>
#include <unordered_set>
#include <utility>
#include <vector>

// If TEST_FRIENDS has value true, the corresponding test is friended to test
// complex private functions.
// This is not good practice. However, after consideration, it was decided that
// - it is not reasonable to make the functions public
// - they have a complexity that should be tested
// - by only testing the overall solution, there is too much code tested at once
#ifndef TEST_FRIENDS
#define TEST_FRIENDS false
#endif
#if TEST_FRIENDS
class GreedySimulator_BasicPrivateFunctions_Test;
class GreedySimulator_EdgePositions_Test;
class GreedySimulator_TrainsOnEdges_Test;
class GreedySimulator_IsOkToEnter_Test;
class GreedySimulator_AbsoluteDistanceMA_Test;
class GreedySimulator_FutureSpeedRestrictionConstraints_Test;
class GreedySimulator_FutureMaxSpeedWithMiddleEdge_Test;
class GreedySimulator_FutureMaxSpeedWithBlockedVertices_Test;
class GreedySimulator_EoMDisplacement_Test;
class GreedySimulator_NextStopMA_Test;
class GreedySimulator_MAandMaxV_Test;
class GreedySimulator_MAtoV_Test;
class GreedySimulator_MoveTrain_Test;
class GreedySimulator_UpdateRearPositions_Test;
class GreedySimulator_ReverseEdgeMA_Test;
class GreedySimulator_ExitVertexOrder_Test;
class GreedySimulator_FutureSpeedRestrictionConstraintsAfterLeaving_Test;
#endif

namespace cda_rail::simulator {

/**
 * @brief After how many time steps without any movement, in which no train has
 *        a reason to wait, a simulation is given up as deadlocked.
 */
inline constexpr int CYCLE_LIMIT = 1000;

/**
 * @brief Simulates the trains of a moving block instance greedily.
 *
 * Every train drives as fast as the moving block separation, its own dynamics,
 * and the orders of the state allow, so that the simulated trajectories are
 * the best ones for the given routing, ordering, and stopping decisions. The
 * simulation advances in time steps of the given length until every train has
 * left the network, or until nothing moves any more, see CYCLE_LIMIT.
 *
 * As in the moving block MILP, a train leaves the network once its rear has
 * passed its exit vertex, which is when its scheduled exit time and speed
 * apply. Until then, it occupies its last edge, beyond whose end the route
 * continues at the edge's speed limit. A train only waits within the network,
 * i.e., at the latest with its front at the exit vertex, unless it is kept
 * behind a solution, see set_position_bound.
 */
class GreedySimulator : public GeneralSimulator {
public:
  // reuse default values
  using GeneralSimulator::simulate;

private:
#if TEST_FRIENDS
  FRIEND_TEST(::GreedySimulator, BasicPrivateFunctions);
  FRIEND_TEST(::GreedySimulator, EdgePositions);
  FRIEND_TEST(::GreedySimulator, TrainsOnEdges);
  FRIEND_TEST(::GreedySimulator, IsOkToEnter);
  FRIEND_TEST(::GreedySimulator, AbsoluteDistanceMA);
  FRIEND_TEST(::GreedySimulator, FutureSpeedRestrictionConstraints);
  FRIEND_TEST(::GreedySimulator, FutureMaxSpeedWithMiddleEdge);
  FRIEND_TEST(::GreedySimulator, FutureMaxSpeedWithBlockedVertices);
  FRIEND_TEST(::GreedySimulator, EoMDisplacement);
  FRIEND_TEST(::GreedySimulator, NextStopMA);
  FRIEND_TEST(::GreedySimulator, MAandMaxV);
  FRIEND_TEST(::GreedySimulator, MAtoV);
  FRIEND_TEST(::GreedySimulator, MoveTrain);
  FRIEND_TEST(::GreedySimulator, UpdateRearPositions);
  FRIEND_TEST(::GreedySimulator, ReverseEdgeMA);
  FRIEND_TEST(::GreedySimulator, ExitVertexOrder);
  FRIEND_TEST(::GreedySimulator, FutureSpeedRestrictionConstraintsAfterLeaving);
#endif

public:
  // ----------------
  // CONSTRUCTOR
  // ----------------
  /**
   * @brief Constructs a greedy simulator from an instance and TTD sections.
   *
   * @param instance Performance optimization instance.
   * @param ttd_sections TTD sections used by the simulator.
   */
  explicit GreedySimulator(
      cda_rail::instances::GeneralPerformanceOptimizationInstance const&
                                       instance,
      std::vector<cda_rail::index_set> ttd_sections);
  /**
   * @brief Constructs a greedy simulator with explicit state vectors.
   *
   * @param instance Performance optimization instance.
   * @param ttd_sections TTD sections used by the simulator.
   * @param train_edges Per-train edge sequences.
   * @param ttd_orders Per-TTD train orders.
   * @param vertex_orders Per-vertex train orders.
   * @param stop_positions Per-train stop positions.
   */
  explicit GreedySimulator(
      cda_rail::instances::GeneralPerformanceOptimizationInstance const&
                                          instance,
      std::vector<cda_rail::index_set>    ttd_sections,
      std::vector<cda_rail::index_vector> train_edges,
      std::vector<cda_rail::index_vector> ttd_orders,
      std::vector<cda_rail::index_vector> vertex_orders,
      std::vector<std::vector<double>>    stop_positions);

  // Rule of 5
  /** @brief Copy constructor. */
  GreedySimulator(GreedySimulator const&) = default;
  /** @brief Move constructor. */
  GreedySimulator(GreedySimulator&&) noexcept = default;
  /** @brief Copy assignment operator. */
  GreedySimulator& operator=(GreedySimulator const&) = default;
  /** @brief Move assignment operator. */
  GreedySimulator& operator=(GreedySimulator&&) noexcept = default;
  /** @brief Virtual destructor. */
  ~GreedySimulator() override = default;

  /**
   * @brief Retrieves the typed performance optimization instance.
   *
   * @return Const pointer to the `GeneralPerformanceOptimizationInstance` for
   * this simulator.
   */
  [[nodiscard]] instances::GeneralPerformanceOptimizationInstance const*
  get_instance() const override {
    return dynamic_cast<
        instances::GeneralPerformanceOptimizationInstance const*>(
        GeneralSimulator::get_instance());
  }

  // ------------------
  // BOUNDS
  // ------------------
  /**
   * @brief How far along its route a train may be at most at a given time.
   *
   * `front` bounds the position of the train's front, and `braking_point`
   * the latest position at which the train has to be able to stop.
   */
  struct PositionBound {
    double front;
    double braking_point;
  };
  /**
   * @brief The PositionBound of train `tr` at time `t`, or `std::nullopt` if
   *        the train is not restricted.
   */
  using PositionBoundFunction =
      std::function<std::optional<PositionBound>(size_t tr, double t)>;

  /**
   * @brief Restricts the trains to the positions given by @p bound.
   *
   * After every time step, a train's braking point must not exceed the bound
   * at the end of that step, and neither must its front. If this is not even
   * possible by braking fully, the train brakes fully until it is behind the
   * bound again. A train only enters the network once its braking point at
   * the entry is within the bound. This replays the speed decisions of a given
   * solution, whose trains are hence not overtaken. As long as a train is
   * restricted, it may wait without the simulation being considered
   * deadlocked.
   *
   * A train whose bound follows its dynamics, i.e., never asks it to brake
   * harder than it can, can always stay behind the bound. It hence leaves no
   * earlier than the train of that solution, so that its exit time is not
   * enforced by apply_exit_time, and it may leave the network as slowly as the
   * train of the solution. Any other train might not be able to stop at its
   * exit vertex in time when following its bound, which apply_exit_time
   * foresees. No train is counted as leaving before its exit time.
   *
   * @param bound The bound, see PositionBoundFunction.
   * @param trains_with_feasible_bound The trains whose bound follows their
   *        dynamics.
   */
  void set_position_bound(PositionBoundFunction bound,
                          index_set trains_with_feasible_bound = {}) {
    m_position_bound             = std::move(bound);
    m_trains_with_feasible_bound = std::move(trains_with_feasible_bound);
  }

  // ------------------
  // SIMULATION
  // ------------------
  /**
   * @brief Runs the greedy simulation in time steps of length @p dt.
   *
   * @param dt Simulation time step in seconds.
   * @param late_entry_possible Whether trains may enter later than scheduled.
   * @param limit_speed_by_leaving_edges Whether leaving edges constrain speed.
   * @param save_trajectories Whether to retain detailed trajectories.
   * @param block_vertices_after_disappearing Whether trains block their last
   * vertex after disappearing on a partial route.
   * @return Simulation results.
   */
  [[nodiscard]] SimulatorResults
  simulate(double dt, bool late_entry_possible,
           bool limit_speed_by_leaving_edges, bool save_trajectories,
           bool block_vertices_after_disappearing) const override;

  /**
   * @brief Decides every open order first come, first served, see
   * GeneralSimulator::first_come_first_served_state.
   *
   * A train gets to a TTD section, or to its exit vertex, once its moving
   * authority would extend into the section, respectively up to the end of
   * its route, i.e., once the order is checked for it, and to its entry
   * vertex once it is due to enter. Trains getting somewhere within the same
   * time step get there in the order in which the simulation handles them,
   * entering ones by their entry times.
   *
   * Two trains that use a stretch of track in opposite directions would block
   * each other if each one entered it from its end. Hence, the stretch,
   * namely every TTD section and vertex from the one at which a train gets to
   * the shared track up to the one at which it leaves it, is given to the
   * train that gets to it first: this train gets to all of them at once. If
   * the other train got to one of them before, or the given state lets it
   * pass one of them before this train, the other train came first and gets
   * to the others before. Since a train of the given state that has not
   * gotten somewhere yet is no obstacle, a stretch of which each train holds
   * one end by the given state still goes to the train getting to it first.
   *
   * If a train misses its entry time that way, it passes before the train
   * that kept it from entering last, at every TTD section and vertex at which
   * the given state leaves their order open, and the orders are decided anew.
   * Since every such retry adds a train to an order of the given state, there
   * are only finitely many.
   */
  [[nodiscard]] std::optional<SimulatorState> first_come_first_served_state(
      double dt, bool late_entry_possible,
      bool limit_speed_by_leaving_edges) const override;

private:
  /** @brief The orders built by first_come_first_served_state. */
  class FirstComeFirstServed;

  // ---------------------------
  // PRIVATE HELPER FUNCTIONS
  // ---------------------------

  /** @brief Positions of a train's rear and front along its route in m. */
  struct TrainPosition {
    double rear;
    double front;
  };

  // Positioning Helper

  /**
   * @brief In which way a train occupies an edge.
   *
   * A train is on an edge if any part of it is, which is the case in
   * particular if it covers the edge entirely without either of its ends being
   * on it.
   */
  struct OnEdgeIndicator {
    bool tr_on_edge;
    bool rear_on_edge;
    bool front_on_edge;
  };
  /** @brief Whether and where a train is on a given edge. */
  struct PosOnEdgeReturn {
    OnEdgeIndicator tr_on_edge_indicator;
    TrainPosition   tr_position_on_edge;
  };
  /**
   * @brief Computes a train's rear/front positions relative to one route edge.
   *
   * @param tr Train index.
   * @param pos Absolute train position on the route.
   * @param edge_number Index of the route edge within the train route.
   * @param milestones Optional cached route-edge milestone positions.
   * @return Edge-occupancy flags together with rear/front coordinates on the
   *         route edge.
   */
  [[nodiscard]] PosOnEdgeReturn
  get_position_on_route_edge(size_t tr, const TrainPosition& pos,
                             size_t              edge_number,
                             std::vector<double> milestones = {}) const;
  /**
   * @brief Computes a train's rear/front positions relative to a network edge.
   *
   * @param tr Train index.
   * @param pos Absolute train position on the route.
   * @param edge_id Network edge index.
   * @param milestones Optional cached route-edge milestone positions.
   * @return Edge-occupancy flags together with rear/front coordinates on the
   *         specified edge.
   */
  [[nodiscard]] PosOnEdgeReturn
  get_position_on_edge(size_t tr, const TrainPosition& pos, size_t edge_id,
                       std::vector<double> milestones = {}) const;

  /** @brief What is_on_ttd is asked about. */
  enum class TTDOccupationType : std::uint8_t {
    OnlyOccupied,
    OnlyBehind,
    OccupiedOrBehind,
  };
  /**
   * @brief Checks whether a train occupies a TTD section or has left it.
   *
   * Only the edges of the section that are on the train's route are
   * considered, since a train can neither occupy nor pass the others.
   *
   * @param tr Train index.
   * @param ttd TTD section index.
   * @param pos Current position of the train.
   * @param occupation_type Whether the train is to be on the section, behind
   *        it, or either of the two.
   * @return `true` if the train is in the requested relation to the section.
   * @throws cda_rail::exceptions::InvalidInputException If @p ttd does not
   *         exist.
   */
  [[nodiscard]] bool is_on_ttd(size_t tr, size_t ttd, const TrainPosition& pos,
                               TTDOccupationType occupation_type =
                                   TTDOccupationType::OnlyOccupied) const;

  /**
   * @brief Determines if a train is at or behind a time-table/track-section
   * location.
   * @param tr Index of the train.
   * @param ttd Index of the time-table/track-section.
   * @param pos Current position of the train.
   * @return `true` if the train is at or behind the TTD, `false` otherwise.
   */
  [[nodiscard]] bool is_on_or_behind_ttd(size_t tr, size_t ttd,
                                         const TrainPosition& pos) const {
    return is_on_ttd(tr, ttd, pos, TTDOccupationType::OccupiedOrBehind);
  }

  /**
   * @brief Determines if a train is behind a given time-table/track-section.
   *
   * @param tr Index of the train.
   * @param ttd Index of the time-table/track-section.
   * @param pos Current position of the train.
   * @return `true` if the train is behind the TTD, `false` otherwise.
   */
  [[nodiscard]] bool is_behind_ttd(size_t tr, size_t ttd,
                                   const TrainPosition& pos) const {
    return is_on_ttd(tr, ttd, pos, TTDOccupationType::OnlyBehind);
  }

  // Entering Helper

  /**
   * @brief Checks whether a train may enter the network at the current state.
   *
   * @param tr Train index.
   * @param train_positions Current per-train positions.
   * @param train_velocities Current per-train velocities.
   * @param trains_in_network Trains currently present in the network.
   * @param tr_on_edges Edge-indexed sets of trains whose routes use the edge.
   * @param trains_left Trains that already left the network, which hence no
   *        longer block a TTD section.
   * @return `true` if the train can safely enter, `false` otherwise.
   */
  [[nodiscard]] bool
  is_ok_to_enter(size_t tr, const std::vector<TrainPosition>& train_positions,
                 const std::vector<double>&        train_velocities,
                 const std::unordered_set<size_t>& trains_in_network,
                 const std::vector<std::unordered_set<size_t>>& tr_on_edges,
                 const std::unordered_set<size_t>& trains_left = {}) const {
    return !entry_blocker(tr, train_positions, train_velocities,
                          trains_in_network, tr_on_edges, trains_left)
                .has_value();
  }
  /**
   * @brief The train that keeps a train from entering the network at the
   *        current state, see is_ok_to_enter.
   *
   * @param also_check_reverse_edges Whether a train on the reverse of an
   *        edge within the braking distance blocks the entry. As in the
   *        moving authority, see get_absolute_distance_ma, the time-aware A*
   *        search disables this for its partial states.
   * @return The train occupying the track within the braking distance of the
   *         entering train, or ahead of it in the order of a TTD section
   *         there, or `std::nullopt` if the train can safely enter.
   */
  [[nodiscard]] std::optional<size_t>
  entry_blocker(size_t tr, const std::vector<TrainPosition>& train_positions,
                const std::vector<double>&        train_velocities,
                const std::unordered_set<size_t>& trains_in_network,
                const std::vector<std::unordered_set<size_t>>& tr_on_edges,
                const std::unordered_set<size_t>&              trains_left = {},
                bool also_check_reverse_edges = true) const;

  /**
   * @brief Determines which trains are due and able to enter at time @p t.
   *
   * @param t Current simulation time.
   * @param tr_present Trains currently in the network.
   * @param tr_left Trains that already left the network.
   * @param tr_finished_simulating Trains whose simulation is already complete.
   * @param late_entry_possible Whether later-than-scheduled entry is allowed.
   * @param buffer_time Time-step-based entry buffer.
   * @return Pair of feasibility flag and set of trains selected to enter.
   */
  [[nodiscard]] std::pair<bool, std::unordered_set<size_t>>
  get_entering_trains(double t, const std::unordered_set<size_t>& tr_present,
                      const std::unordered_set<size_t>& tr_left,
                      const std::unordered_set<size_t>& tr_finished_simulating,
                      bool late_entry_possible, double buffer_time) const;

  // Moving Authority Helper

  /**
   * @brief Computes the maximal distance a train front can advance in one step.
   *
   * @param train Train object containing dynamic limits.
   * @param v_0 Current train speed.
   * @param dt Simulation time step.
   * @return Maximal forward displacement in the time step.
   */
  [[nodiscard]] static double max_displacement(const Train& train, double v_0,
                                               double dt);

  /**
   * @brief Computes a moving-authority limit induced by other trains.
   *
   * @param tr Train index.
   * @param max_displacement Current upper bound on forward displacement.
   * @param train_positions Current per-train positions.
   * @param train_velocities Current per-train velocities.
   * @param trains_in_network Trains currently present in the network.
   * @param trains_left Trains that already left the network.
   * @param tr_on_edges Edge-indexed sets of trains whose routes use the edge.
   * @param also_check_reverse_edges Whether opposite-direction conflicts are
   *        considered.
   * @return Distance-based moving-authority limit for the train.
   */
  [[nodiscard]] double get_absolute_distance_ma(
      size_t tr, double max_displacement,
      const std::vector<TrainPosition>&              train_positions,
      const std::vector<double>&                     train_velocities,
      const std::unordered_set<size_t>&              trains_in_network,
      const std::unordered_set<size_t>&              trains_left,
      const std::vector<std::unordered_set<size_t>>& tr_on_edges,
      bool also_check_reverse_edges) const;

  /**
   * @brief Applies an upcoming edge-speed restriction to MA and speed bounds.
   *
   * @param ma Current moving-authority limit.
   * @param max_v Current speed limit.
   * @param pos Current train-front position.
   * @param vertex_pos Route position of the next relevant vertex.
   * @param v_0 Current train speed.
   * @param v_m Speed limit to apply beyond the vertex.
   * @param d Train deceleration.
   * @param dt Simulation time step.
   * @return Updated moving-authority and speed limits.
   */
  [[nodiscard]] static PosVel speed_restriction_helper(double ma, double max_v,
                                                       double pos,
                                                       double vertex_pos,
                                                       double v_0, double v_m,
                                                       double d, double dt);

  /** @brief A train's moving authority in m and its speed limit in m/s. */
  struct MaAndMaxVResult {
    double ma;
    double max_v;
  };
  /**
   * @brief Computes future speed and MA constraints along the current route.
   *
   * @param tr Train index.
   * @param train Train object containing dynamic limits.
   * @param pos Current train-front position.
   * @param v_0 Current train speed.
   * @param max_displacement Current upper bound on forward displacement.
   * @param current_time Current simulation time.
   * @param dt Simulation time step.
   * @param blocked_vertices Vertices currently blocked by headway.
   * @param also_limit_by_leaving_edges Whether already-left edges still impose
   *        speed constraints.
   * @return Combined moving-authority and speed limits.
   */
  [[nodiscard]] MaAndMaxVResult
  get_future_max_speed_constraints(size_t tr, const Train& train, double pos,
                                   double v_0, double max_displacement,
                                   double current_time, double dt,
                                   cda_rail::index_set const& blocked_vertices,
                                   bool also_limit_by_leaving_edges) const;

  /**
   * @brief Limits moving authority and speed so that the train's rear does
   *        not pass the exit vertex before the train's exit time.
   *
   * The train slows down just enough to leave exactly at its exit time, by
   * braking fully as late as possible, also after its front has passed the
   * exit vertex. It must not stop outside the network, though, i.e., there it
   * drives at least at V_MIN, as in the moving block MILP. Hence, its front
   * only passes the exit vertex if the train can then leave without stopping
   * and not before its exit time. Otherwise, it waits with its front at the
   * exit vertex until waiting any longer would make it leave late.
   *
   * @param tr Train index.
   * @param train Train object containing dynamic limits.
   * @param pos Current train-front position, before the train has left.
   * @param v_0 Current train speed.
   * @param ma_and_max_v Current moving-authority and speed limits.
   * @param current_time Time at the end of the time step.
   * @param dt Simulation time step.
   * @return Moving-authority and speed limits respecting the exit time.
   */
  [[nodiscard]] PosVel apply_exit_time(size_t tr, const Train& train,
                                       double pos, double v_0,
                                       PosVel ma_and_max_v, double current_time,
                                       double dt) const;

  /**
   * @brief Earliest time at which the train's rear passes the exit vertex in
   *        the simulation if the train is not hindered otherwise.
   *
   * @param tr Train index.
   * @param train Train object containing dynamic limits.
   * @param pos Train-front position at the start.
   * @param v_0 Train speed at the start.
   * @param start_time Time of the start.
   * @param dt Simulation time step.
   * @return Time at which the rear passes the exit vertex, or INF if the
   *         train does not get there.
   */
  [[nodiscard]] double earliest_exit(size_t tr, const Train& train, double pos,
                                     double v_0, double start_time,
                                     double dt) const;

  /**
   * @brief Converts a next-stop position into a moving-authority distance.
   *
   * @param max_displacement Maximal forward displacement in the time step.
   * @param pos Current train-front position.
   * @param next_stop_pos Route position of the next stop.
   * @return Moving-authority distance toward the next stop.
   */
  [[nodiscard]] static double
  get_next_stop_ma(double max_displacement, double pos, double next_stop_pos);

  /**
   * @brief Limits moving authority by the exit-vertex order, if applicable.
   *
   * @param tr Train index.
   * @param pos Current train-front position.
   * @param max_displacement Current upper bound on forward displacement.
   * @param trains_in_network Trains currently present in the network.
   * @param trains_left Trains that already left the network.
   * @return Moving-authority limit respecting exit ordering.
   */
  [[nodiscard]] double
  get_exit_vertex_order_ma(size_t tr, double pos, double max_displacement,
                           const std::unordered_set<size_t>& trains_in_network,
                           const std::unordered_set<size_t>& trains_left) const;
  /**
   * @brief Checks whether another train still blocks this train's exit vertex.
   *
   * @param tr Train index.
   * @param trains_in_network Trains currently present in the network.
   * @param trains_left Trains that already left the network.
   * @return `true` if the exit vertex is still blocked by ordering, `false`
   *         otherwise.
   */
  [[nodiscard]] bool
  is_exit_vertex_blocked(size_t                            tr,
                         const std::unordered_set<size_t>& trains_in_network,
                         const std::unordered_set<size_t>& trains_left) const;

  /**
   * @brief Limits moving authority and speed by the position bound, if one is
   *        set.
   *
   * Neither limit asks for more than braking fully, which keeps the braking
   * point where it is.
   *
   * @param tr Train index.
   * @param pos Current train-front position.
   * @param v_0 Current train speed.
   * @param ma_and_max_v Current moving-authority and speed limits.
   * @param t Time at the end of the time step.
   * @param dt Simulation time step.
   * @return Moving-authority and speed limits respecting the position bound.
   */
  [[nodiscard]] MaAndMaxVResult
  apply_position_bound(size_t tr, double pos, double v_0,
                       MaAndMaxVResult ma_and_max_v, double t, double dt) const;

  /**
   * @brief Combines stop, ordering, occupancy, and speed constraints.
   *
   * @param tr Train index.
   * @param train_velocities Current per-train velocities.
   * @param next_stop Optional index of the next scheduled stop.
   * @param current_time Current simulation time.
   * @param dt Simulation time step.
   * @param blocked_vertices Vertices currently blocked by headway.
   * @param train_positions Current per-train positions.
   * @param trains_in_network Trains currently present in the network.
   * @param trains_left Trains that already left the network.
   * @param tr_on_edges Edge-indexed sets of trains whose routes use the edge.
   * @param also_limit_speed_by_leaving_edges Whether already-left edges still
   *        impose speed constraints.
   * @param also_check_reverse_edges Whether opposite-direction conflicts are
   *        considered.
   * @return Combined moving-authority and speed bounds.
   */
  [[nodiscard]] MaAndMaxVResult
  get_ma_and_maxv(size_t tr, const std::vector<double>& train_velocities,
                  std::optional<size_t> next_stop, double current_time,
                  double dt, cda_rail::index_set const& blocked_vertices,
                  const std::vector<TrainPosition>& train_positions,
                  const std::unordered_set<size_t>& trains_in_network,
                  const std::unordered_set<size_t>& trains_left,
                  const std::vector<std::unordered_set<size_t>>& tr_on_edges,
                  bool also_limit_speed_by_leaving_edges,
                  bool also_check_reverse_edges) const;

  // MA to Speed Helper

  /**
   * @brief Converts a moving-authority limit into a feasible next-step speed.
   *
   * @param v_0 Current train speed.
   * @param ma Moving-authority distance.
   * @param d Train deceleration.
   * @param dt Simulation time step.
   * @return Feasible speed at the end of the time step.
   */
  [[nodiscard]] static double get_v1_from_ma(double v_0, double ma, double d,
                                             double dt);

  // Train Movement Helper

  /**
   * @brief Distance a train covers within one time step.
   *
   * The train changes its speed linearly from v_0 to v_1 but never passes its
   * moving authority. If it ends the time step slower than V_MIN within
   * STOP_TOLERANCE of its moving authority, it stops exactly there.
   *
   * @param v_0 Initial speed.
   * @param v_1 End-of-step speed.
   * @param ma Moving-authority distance.
   * @param dt Simulation time step.
   * @return Distance covered, which is 0 if it is below EPS.
   */
  [[nodiscard]] static double move_distance(double v_0, double v_1, double ma,
                                            double dt);

  /**
   * @brief Advances a train front position for one time step by
   *        move_distance().
   *
   * @param tr Train index.
   * @param v_0 Initial speed.
   * @param v_1 End-of-step speed.
   * @param ma Moving-authority distance.
   * @param dt Simulation time step.
   * @param train_positions Train positions updated in place.
   * @return `true` if the train moved forward, `false` otherwise.
   */
  [[nodiscard]] static bool
  move_train(size_t tr, double v_0, double v_1, double ma, double dt,
             std::vector<TrainPosition>& train_positions);

  /**
   * @brief Updates rear positions after front positions were advanced.
   *
   * @param train_positions Train positions updated in place.
   */
  void update_rear_positions(std::vector<TrainPosition>& train_positions) const;

  // Final State Helper

  /**
   * @brief What a train has reached at the end of its (partial) route.
   *
   * `Network` if that end is its exit vertex, which the train's rear has
   * passed, `Station` if it is a stop still to be served, and `Edge` if it is
   * neither, which is the case while the route is still being extended.
   * `None` if the train is not there yet.
   */
  enum class DestinationType : std::uint8_t { None, Network, Station, Edge };
  /**
   * @brief Classifies what destination a train has reached, if any.
   *
   * @param tr Train index.
   * @param train_pos Current train positions.
   * @param has_stop_left Whether the train still has an unsatisfied stop.
   * @return Destination classification for the train.
   */
  [[nodiscard]] DestinationType
  tr_reached_end(size_t tr, const std::vector<TrainPosition>& train_pos,
                 bool has_stop_left) const;

  // Distance helper
  /** @brief Whether a vertex is on a train's route and where. */
  struct VertexRoutePos {
    bool   is_on_route;
    double pos;
  };
  /**
   * @brief Returns the route position of a vertex for a given train route.
   *
   * @param tr Train index.
   * @param vertex Vertex index.
   * @return Flag indicating whether the vertex lies on the route together with
   *         its route position if it does.
   */
  [[nodiscard]] VertexRoutePos get_vertex_pos(size_t tr, size_t vertex) const;

  /** @brief See set_position_bound; empty if the trains are free. */
  PositionBoundFunction m_position_bound;
  /** @brief See set_position_bound. */
  index_set m_trains_with_feasible_bound;
  /**
   * @brief Called with a train and the position on its route up to which it
   *        needs the orders of the TTD sections and vertices of its route,
   *        right before one of them is checked, see
   *        first_come_first_served_state; empty otherwise.
   */
  std::function<void(size_t tr, double pos)> m_order_request;
  /**
   * @brief Called with a train that misses its entry time, and the train that
   *        kept it from entering last, if any, right before the simulation
   *        fails, see first_come_first_served_state; empty otherwise.
   */
  std::function<void(size_t tr, std::optional<size_t> blocker)> m_entry_missed;
};

} // namespace cda_rail::simulator

#endif // CDA_RAIL_SIMULATOR_GREEDYSIMULATOR_HPP
