#include "CustomExceptions.hpp"
#include "Definitions.hpp"
#include "datastructure/RailwayNetwork.hpp"
#include "probleminstances/GeneralPerformanceOptimizationInstance.hpp"
#include "solver/simulation-based/GenPOMovingBlockSimulationSolver.hpp"
#include "solver/simulation-based/RoutingSolution.hpp"
#include "solver/simulation-based/RoutingSolver.hpp"
#include "solver/simulation-based/SimulationInstance.hpp"
#include "solver/simulation-based/SolverResult.hpp"
#include "solver/simulation-based/TrainTrajectory.hpp"
#include "solver/simulation-based/TrainTrajectorySet.hpp"

#include "gtest/gtest.h"
#include <chrono>
#include <cstddef>
#include <limits>
#include <string>
#include <vector>

using namespace cda_rail;
using namespace cda_rail::solver::simulation_based;

// NOLINTBEGIN
// (clang-analyzer-deadcode.DeadStores,misc-const-correctness,clang-diagnostic-unused-result)

namespace {
// One edge of 1000 m from v0 to v1 with a speed limit of 10 m/s. Every train
// is 100 m long, may drive at 10 m/s and accelerates and decelerates with
// 1 m/s^2, so that its braking distance at 10 m/s is 50 m. The trains enter at
// the given times with 10 m/s and are scheduled to leave 110 s later, which is
// exactly when their rear passes v1 if they drive at 10 m/s all the way.
instances::GeneralPerformanceOptimizationInstance
one_edge_instance(const std::vector<double>& entry_times) {
  Network    network;
  const auto v0 = network.add_vertex("v0", VertexType::TTD, 0);
  const auto v1 = network.add_vertex("v1", VertexType::TTD, 0);
  network.add_edge(v0, v1, 1000, 10, true);

  instances::GeneralPerformanceOptimizationInstance instance(network);
  for (size_t tr = 0; tr < entry_times.size(); ++tr) {
    instance.add_train("Train" + std::to_string(tr + 1), 100, 10, 1, 1, true,
                       entry_times.at(tr), 10, v0, entry_times.at(tr) + 110, 10,
                       v1, 1);
  }
  return instance;
}

// Two edges of 500 m, v0 -> v1 -> v2, with a speed limit of 10 m/s, the first
// of which is a station. The train of one_edge_instance enters at 0 and has to
// stop there with its front at v1, i.e., at 500 m. Its service starts no
// earlier than 40 and lasts 30 s.
instances::GeneralPerformanceOptimizationInstance station_instance() {
  Network    network;
  const auto v0    = network.add_vertex("v0", VertexType::TTD, 0);
  const auto v1    = network.add_vertex("v1", VertexType::TTD, 0);
  const auto v2    = network.add_vertex("v2", VertexType::TTD, 0);
  const auto v0_v1 = network.add_edge(v0, v1, 500, 10, true);
  const auto v1_v2 = network.add_edge(v1, v2, 500, 10, true);
  network.add_successor(v0_v1, v1_v2);

  instances::GeneralPerformanceOptimizationInstance instance(network);
  instance.add_train("Train1", 100, 10, 1, 1, true, 0, 10, v0, 100, 10, v2, 1);
  instance.add_empty_station("Station");
  instance.add_track_to_station("Station", v0_v1);
  instance.insert_stop("Train1", "Station", 40, 30);
  return instance;
}

// Always drives as fast as possible
RoutingSolution full_speed() {
  return {.v_targets = {.targets = {{0, 100.0}}}, .switch_directions = {}};
}

// The invariants every solution of the solver has to satisfy, in particular,
// simulating its decisions with the greedy simulator of the toolkit has to
// reproduce its exit and stop times.
void expect_valid_solution(
    const instances::SolGeneralPerformanceOptimizationInstance& sol) {
  ASSERT_TRUE(sol.has_solution());
  EXPECT_EQ(sol.get_status(), SolutionStatus::Feasible);
  EXPECT_EQ(sol.get_lower_bound(), 0);
  EXPECT_TRUE(sol.check_consistency());

  const auto&                      instance = *sol.get_instance();
  std::vector<double>              exit_times;
  std::vector<std::vector<double>> stop_times;
  for (const auto& train : instance.get_const_train_list()) {
    const auto& tr_name = train.get_name();
    const auto  tr = instance.get_const_train_list().get_train_index(tr_name);
    const auto& schedule = instance.get_const_schedule(tr);
    exit_times.push_back(sol.get_exit_time(tr_name));
    EXPECT_GE(exit_times.back(), schedule.get_exit_time()) << tr_name;
    stop_times.push_back(sol.get_stop_times(tr_name));
    ASSERT_EQ(stop_times.back().size(), schedule.get_stops().size()) << tr_name;
    for (size_t stop = 0; stop < stop_times.back().size(); ++stop) {
      EXPECT_GE(stop_times.back().at(stop),
                schedule.get_stops().at(stop).get_service_time())
          << tr_name << ", stop " << stop;
    }
  }
  EXPECT_NEAR(sol.get_obj(), instance.get_objective_val(exit_times, stop_times),
              1e-6);

  // The evaluation notices standstills only at its time steps, and its line
  // speed approximation arrives early and then waits, which costs up to about
  // a second. A conflict would delay a train much more.
  constexpr double EVALUATION_DT  = 1;
  constexpr double TIME_TOLERANCE = EVALUATION_DT + 1;
  auto             evaluated      = sol;
  evaluated.evaluate(EVALUATION_DT);
  ASSERT_TRUE(evaluated.get_evaluation().has_value());
  const auto& evaluation = evaluated.get_evaluation().value();
  EXPECT_TRUE(evaluation.trains_violating_dynamics.empty());
  ASSERT_TRUE(evaluation.trajectory.success);
  for (size_t tr = 0; tr < exit_times.size(); ++tr) {
    EXPECT_NEAR(evaluation.trajectory.exit_times.at(tr), exit_times.at(tr),
                TIME_TOLERANCE)
        << "train " << tr;
    for (size_t stop = 0; stop < stop_times.at(tr).size(); ++stop) {
      EXPECT_NEAR(evaluation.trajectory.stop_times.at(tr).at(stop),
                  stop_times.at(tr).at(stop), TIME_TOLERANCE)
          << "train " << tr << ", stop " << stop;
    }
  }
  EXPECT_TRUE(evaluation.greedy.success);
}

SolverStrategyMBSimulation strategy(SearchMethod method) {
  return {.search_method  = method,
          .max_stall_time = 1,
          .genetic_params = {.population = 50, .gen_max = 20, .stall_max = 5},
          .seed           = 42};
}

const std::vector<SearchMethod>& all_search_methods() {
  static const std::vector<SearchMethod> METHODS{
      SearchMethod::Random,  SearchMethod::RandomLocal,
      SearchMethod::Greedy,  SearchMethod::Grasp,
      SearchMethod::Genetic, SearchMethod::GeneticLocal,
  };
  return METHODS;
}
} // namespace

TEST(GenPOMovingBlockSimulationSolver, SimulationInstance) {
  const auto               instance = one_edge_instance({0, 20});
  const SimulationInstance simulation_instance(instance, 50);

  // The trains are scheduled to leave at 110 and 130
  EXPECT_EQ(simulation_instance.get_last_timestep(0), 160);
  EXPECT_EQ(simulation_instance.get_last_timestep(1), 180);
  EXPECT_EQ(simulation_instance.get_entry_timestep(0), 0);
  EXPECT_EQ(simulation_instance.get_entry_timestep(1), 20);
  EXPECT_EQ(simulation_instance.get_n_switch_vars(), 1);
  EXPECT_EQ(simulation_instance.get_usable_edges(0), index_set({0}));
  EXPECT_EQ(simulation_instance.get_section_of_edge(0), std::nullopt);
  EXPECT_EQ(simulation_instance.get_track_of_edge(0), 0);
  EXPECT_DOUBLE_EQ(simulation_instance.get_latest_exit_time(0), 160);
  // Both trains leave 50 s late
  EXPECT_DOUBLE_EQ(simulation_instance.get_objective_upper_bound(), 100);

  EXPECT_THROW(SimulationInstance(instance, -1),
               exceptions::InvalidInputException);
  EXPECT_THROW(SimulationInstance(one_edge_instance({0.5}), 50),
               exceptions::InvalidInputException);

  // The deadline of a train is rounded down to a time step
  EXPECT_EQ(SimulationInstance(instance, 50.5).get_last_timestep(0), 160);

  // A train that enters faster than its maximal speed
  Network    network;
  const auto v0 = network.add_vertex("v0", VertexType::TTD, 0);
  const auto v1 = network.add_vertex("v1", VertexType::TTD, 0);
  network.add_edge(v0, v1, 1000, 10, true);
  instances::GeneralPerformanceOptimizationInstance too_fast(network);
  too_fast.add_train("Train1", 100, 10, 1, 1, true, 0, 11, v0, 110, 10, v1, 1);
  EXPECT_THROW(SimulationInstance(too_fast, 50),
               exceptions::InvalidInputException);

  // Reverse edges of different lengths
  auto uneven = one_edge_instance({0});
  uneven.get_editable_network().add_edge(1, 0, 999, 10, true);
  EXPECT_THROW(SimulationInstance(uneven, 50),
               exceptions::InvalidInputException);
}

TEST(GenPOMovingBlockSimulationSolver, SpeedTargets) {
  const SpeedTargets targets{.targets = {{5, 3.0}, {10, 7.0}}};
  EXPECT_EQ(targets.find_target_speed(0), 3);
  EXPECT_EQ(targets.find_target_speed(5), 3);
  EXPECT_EQ(targets.find_target_speed(9), 3);
  EXPECT_EQ(targets.find_target_speed(10), 7);
  EXPECT_EQ(targets.find_target_speed(20), 7);

  EXPECT_THROW((void)SpeedTargets{}.find_target_speed(0),
               exceptions::ConsistencyException);
}

TEST(GenPOMovingBlockSimulationSolver, TrajectoryAccelerationAndExit) {
  // The instance of GenPOMovingBlockAStarSolver.SimpleSolutionExtraction: the
  // train enters at 10 standing still, accelerates with 2 m/s^2 to the speed
  // limit of 20 m/s, which it reaches at 20 after 100 m, and its rear passes
  // the exit vertex at 600 m at 45.
  Network    network;
  const auto v0    = network.add_vertex("v0", VertexType::TTD, 60);
  const auto v1    = network.add_vertex("v1", VertexType::TTD, 30);
  const auto v0_v1 = network.add_edge(v0, v1, 500, 20, true);

  instances::GeneralPerformanceOptimizationInstance instance(network);
  instance.add_train("Train1", 100, 50, 2, 1, true, 10, 0, v0, 10, 20, v1, 1);
  const SimulationInstance simulation_instance(instance, 100);

  const TrainTrajectory trajectory(simulation_instance, 0, full_speed());
  EXPECT_EQ(trajectory.get_edges(), index_vector({v0_v1}));
  EXPECT_EQ(trajectory.get_edge_starts(), std::vector<double>({0, 500}));
  EXPECT_TRUE(trajectory.reaches_exit());
  EXPECT_EQ(trajectory.get_first_timestep(), 10);
  EXPECT_EQ(trajectory.get_last_timestep(), 44);
  for (size_t t = 10; t <= 20; ++t) {
    const auto dt = static_cast<double>(t - 10);
    EXPECT_NEAR(trajectory.get_speed(t), 2 * dt, 1e-6) << t;
    EXPECT_NEAR(trajectory.get_position(t), dt * dt, 1e-6) << t;
  }
  for (size_t t = 21; t <= 44; ++t) {
    EXPECT_NEAR(trajectory.get_speed(t), 20, 1e-6) << t;
    EXPECT_NEAR(trajectory.get_position(t), 100 + (20.0 * (t - 20)), 1e-6) << t;
  }
  ASSERT_TRUE(trajectory.get_rear_exit_time().has_value());
  EXPECT_NEAR(trajectory.get_rear_exit_time().value(), 45, 1e-6);
  EXPECT_NEAR(trajectory.get_exit_time(simulation_instance).value(), 45, 1e-6);
  EXPECT_EQ(trajectory.missed_stops(), 0);
  EXPECT_EQ(trajectory.remaining_route_fraction(simulation_instance), 0);

  // Only the samples of the acceleration and the exit are kept
  instances::SolGeneralPerformanceOptimizationInstance sol(instance);
  sol.reset_routes();
  trajectory.add_to_solution(simulation_instance, sol);
  EXPECT_EQ(sol.get_const_solution_routes().get_route("Train1").size(), 1);
  const auto times = sol.get_train_times("Train1");
  ASSERT_EQ(times.size(), 12);
  EXPECT_EQ(times.at(10), 20);
  EXPECT_NEAR(times.at(11), 45, 1e-6);
  EXPECT_NEAR(sol.get_train_pos("Train1", times.at(11)), 600, 1e-6);
  EXPECT_NEAR(sol.get_train_speed("Train1", times.at(11)), 20, 1e-6);
}

TEST(GenPOMovingBlockSimulationSolver, TrajectorySpeedTarget) {
  // Driving at 5 m/s, the rear passes the exit vertex at 1100 m after 220 s
  const auto               instance = one_edge_instance({0});
  const SimulationInstance simulation_instance(instance, 200);

  const TrainTrajectory trajectory(
      simulation_instance, 0,
      {.v_targets = {.targets = {{0, 5.0}}}, .switch_directions = {}});
  // Braking with 1 m/s^2 from 10 m/s to 5 m/s
  EXPECT_NEAR(trajectory.get_speed(5), 5, 1e-6);
  EXPECT_NEAR(trajectory.get_position(5), 37.5, 1e-6);
  EXPECT_NEAR(trajectory.get_speed(100), 5, 1e-6);
  ASSERT_TRUE(trajectory.get_rear_exit_time().has_value());
  EXPECT_NEAR(trajectory.get_rear_exit_time().value(), 5 + (1062.5 / 5), 1e-6);
}

TEST(GenPOMovingBlockSimulationSolver, TrajectoryStop) {
  // Driving at 10 m/s, the train starts braking at 450 m at 45 and arrives at
  // 55. It waits until the end of the service at 85 and accelerates to 10 m/s
  // until 95 at 550 m, so that its rear passes the exit vertex at 1100 m at
  // 150.
  const auto               instance = station_instance();
  const SimulationInstance simulation_instance(instance, 100);

  const TrainTrajectory trajectory(simulation_instance, 0, full_speed());
  EXPECT_EQ(trajectory.get_edges(), index_vector({0, 1}));
  ASSERT_EQ(trajectory.get_arrival_times().size(), 1);
  ASSERT_TRUE(trajectory.get_arrival_times().at(0).has_value());
  EXPECT_NEAR(trajectory.get_arrival_times().at(0).value(), 55, 1e-6);
  EXPECT_NEAR(trajectory.get_position(55), 500, 1e-6);
  for (size_t t = 55; t <= 85; ++t) {
    EXPECT_NEAR(trajectory.get_speed(t), 0, 1e-6) << t;
    EXPECT_NEAR(trajectory.get_position(t), 500, 1e-6) << t;
  }
  EXPECT_GT(trajectory.get_speed(86), 0);
  EXPECT_NEAR(trajectory.get_position(95), 550, 1e-6);
  ASSERT_TRUE(trajectory.get_rear_exit_time().has_value());
  EXPECT_NEAR(trajectory.get_rear_exit_time().value(), 150, 1e-6);
  EXPECT_EQ(trajectory.missed_stops(), 0);
}

TEST(GenPOMovingBlockSimulationSolver, TrajectoryStopsAtExitWithoutSpeed) {
  // If the train has to leave with 0 m/s, its rear stops at the exit vertex.
  // It brakes from 10 m/s from 1050 m at 105 and stops at 1100 m at 115.
  auto instance = one_edge_instance({0});
  instance.editable_schedule(0).set_exit_velocity(0);
  const SimulationInstance simulation_instance(instance, 100);

  const TrainTrajectory trajectory(simulation_instance, 0, full_speed());
  ASSERT_TRUE(trajectory.get_rear_exit_time().has_value());
  EXPECT_NEAR(trajectory.get_rear_exit_time().value(), 115, 1e-6);
}

TEST(GenPOMovingBlockSimulationSolver, TrajectoryEndsInDeadEnd) {
  // The first switch direction passes the exit at b and leads around the loop
  // a -> b -> c -> a, after which the route cannot continue
  Network    network;
  const auto v0   = network.add_vertex("v0", VertexType::TTD, 0);
  const auto a    = network.add_vertex("a", VertexType::TTD, 0);
  const auto b    = network.add_vertex("b", VertexType::TTD, 0);
  const auto c    = network.add_vertex("c", VertexType::TTD, 0);
  const auto v1   = network.add_vertex("v1", VertexType::TTD, 0);
  const auto v0_a = network.add_edge(v0, a, 100, 10, true);
  const auto a_b  = network.add_edge(a, b, 100, 10, true);
  const auto b_c  = network.add_edge(b, c, 100, 10, true);
  const auto c_a  = network.add_edge(c, a, 100, 10, true);
  const auto b_v1 = network.add_edge(b, v1, 100, 10, true);
  network.add_successor(v0_a, a_b);
  network.add_successor(a_b, b_c);
  network.add_successor(a_b, b_v1);
  network.add_successor(b_c, c_a);
  network.add_successor(c_a, a_b);
  instances::GeneralPerformanceOptimizationInstance instance(network);
  instance.add_train("Train1", 10, 10, 1, 1, true, 0, 0, v0, 100, 10, v1, 1);
  const SimulationInstance simulation_instance(instance, 100);

  const TrainTrajectory trajectory(simulation_instance, 0, full_speed());
  EXPECT_EQ(trajectory.get_edges(), index_vector({v0_a, a_b, b_c, c_a}));
  EXPECT_FALSE(trajectory.reaches_exit());
  EXPECT_EQ(trajectory.remaining_route_fraction(simulation_instance), 1);
}

TEST(GenPOMovingBlockSimulationSolver, TrajectoryNeedsAnEdgeToEnter) {
  // The only edge leads to the entry vertex
  auto instance = one_edge_instance({0});
  instance.editable_schedule(0).set_entry_vertex(1);
  instance.editable_schedule(0).set_exit_vertex(0);
  const SimulationInstance simulation_instance(instance, 50);
  EXPECT_THROW(TrainTrajectory(simulation_instance, 0, full_speed()),
               exceptions::ConsistencyException);
}

TEST(GenPOMovingBlockSimulationSolver, TrajectoryThatCannotBrakeDoesNotLeave) {
  // Entering with 10 m/s, the train cannot keep a speed limit of 5 m/s
  auto too_fast = one_edge_instance({0});
  too_fast.get_editable_network().change_edge_max_speed(0, 5);
  const SimulationInstance too_fast_simulation(too_fast, 50);
  EXPECT_FALSE(TrainTrajectory(too_fast_simulation, 0, full_speed())
                   .get_rear_exit_time()
                   .has_value());

  // A train of 1 m entering with 10 m/s cannot stop at the exit vertex 3 m
  // ahead
  Network    network;
  const auto v0 = network.add_vertex("v0", VertexType::TTD, 0);
  const auto v1 = network.add_vertex("v1", VertexType::TTD, 0);
  network.add_edge(v0, v1, 3, 10, true);
  instances::GeneralPerformanceOptimizationInstance too_close(network);
  too_close.add_train("Train1", 1, 10, 1, 1, true, 0, 10, v0, 110, 0, v1, 1);
  const SimulationInstance too_close_simulation(too_close, 50);
  EXPECT_FALSE(TrainTrajectory(too_close_simulation, 0, full_speed())
                   .get_rear_exit_time()
                   .has_value());

  // Entering with 4 m/s and decelerating with 5 m/s^2, the train stops within
  // a time step, but even then passes the speed limit of 1 m/s at 1 m with
  // about 2.45 m/s
  Network    limit_network;
  const auto u0    = limit_network.add_vertex("v0", VertexType::TTD, 0);
  const auto u1    = limit_network.add_vertex("v1", VertexType::TTD, 0);
  const auto u2    = limit_network.add_vertex("v2", VertexType::TTD, 0);
  const auto u0_u1 = limit_network.add_edge(u0, u1, 1, 4, true);
  const auto u1_u2 = limit_network.add_edge(u1, u2, 100, 1, true);
  limit_network.add_successor(u0_u1, u1_u2);
  instances::GeneralPerformanceOptimizationInstance limit_too_close(
      limit_network);
  limit_too_close.add_train("Train1", 0.1, 4, 1, 5, true, 0, 4, u0, 200, 1, u2,
                            1);
  const SimulationInstance limit_too_close_simulation(limit_too_close, 500);
  EXPECT_FALSE(TrainTrajectory(limit_too_close_simulation, 0, full_speed())
                   .get_rear_exit_time()
                   .has_value());

  // Entering with 1 m/s and decelerating with 1 m/s^2, the rear of the train of
  // 0.1 m can just stop at the exit vertex, i.e., at 0.5 m, but passes the
  // speed limit of 0.5 m/s at 0.2 m with about 0.775 m/s
  Network    stop_network;
  const auto w0    = stop_network.add_vertex("v0", VertexType::TTD, 0);
  const auto w1    = stop_network.add_vertex("v1", VertexType::TTD, 0);
  const auto w2    = stop_network.add_vertex("v2", VertexType::TTD, 0);
  const auto w0_w1 = stop_network.add_edge(w0, w1, 0.2, 1, true);
  const auto w1_w2 = stop_network.add_edge(w1, w2, 0.2, 0.5, true);
  stop_network.add_successor(w0_w1, w1_w2);
  instances::GeneralPerformanceOptimizationInstance limit_before_stop(
      stop_network);
  limit_before_stop.add_train("Train1", 0.1, 1, 1, 1, true, 0, 1, w0, 10, 0, w2,
                              1);
  const SimulationInstance limit_before_stop_simulation(limit_before_stop, 100);
  EXPECT_FALSE(TrainTrajectory(limit_before_stop_simulation, 0, full_speed())
                   .get_rear_exit_time()
                   .has_value());
}

TEST(GenPOMovingBlockSimulationSolver,
     TrajectoryBrakesForSpeedLimitAtLowSpeed) {
  // The train decelerates with 5 m/s^2, i.e., it can stop within a time step
  // from its maximal speed of 4 m/s, and the speed limit drops to 1 m/s at
  // 100 m
  Network    network;
  const auto v0    = network.add_vertex("v0", VertexType::TTD, 0);
  const auto v1    = network.add_vertex("v1", VertexType::TTD, 0);
  const auto v2    = network.add_vertex("v2", VertexType::TTD, 0);
  const auto v0_v1 = network.add_edge(v0, v1, 100, 4, true);
  const auto v1_v2 = network.add_edge(v1, v2, 100, 1, true);
  network.add_successor(v0_v1, v1_v2);
  instances::GeneralPerformanceOptimizationInstance instance(network);
  instance.add_train("Train1", 1, 4, 1, 5, true, 0, 4, v0, 50, 1, v2, 1);
  const SimulationInstance simulation_instance(instance, 500);

  const TrainTrajectory trajectory(simulation_instance, 0, full_speed());
  ASSERT_TRUE(trajectory.get_rear_exit_time().has_value());
  for (size_t t = trajectory.get_first_timestep();
       t <= trajectory.get_last_timestep(); ++t) {
    if (trajectory.get_position(t) > 100 + 1e-6) {
      EXPECT_LE(trajectory.get_speed(t), 1 + 1e-6) << t;
    }
  }
}

TEST(GenPOMovingBlockSimulationSolver, TrajectoryStopsBeforeLowerSpeedLimit) {
  // Entering with 4 m/s, the rear of the train of 0.1 m has to stop at the exit
  // vertex, i.e., at 1.8 m. Braking uniformly to this point, it would pass the
  // speed limit of 1 m/s at 1.6 m with about 1.33 m/s, so it stops at 1.6 m
  // with its deceleration of 5 m/s^2 instead.
  Network    network;
  const auto v0    = network.add_vertex("v0", VertexType::TTD, 0);
  const auto v1    = network.add_vertex("v1", VertexType::TTD, 0);
  const auto v2    = network.add_vertex("v2", VertexType::TTD, 0);
  const auto v0_v1 = network.add_edge(v0, v1, 1.6, 4, true);
  const auto v1_v2 = network.add_edge(v1, v2, 0.1, 1, true);
  network.add_successor(v0_v1, v1_v2);
  instances::GeneralPerformanceOptimizationInstance instance(network);
  instance.add_train("Train1", 0.1, 4, 1, 5, true, 0, 4, v0, 10, 0, v2, 1);
  const SimulationInstance simulation_instance(instance, 100);

  const TrainTrajectory trajectory(simulation_instance, 0, full_speed());
  EXPECT_NEAR(trajectory.get_position(1), 1.6, 1e-6);
  EXPECT_EQ(trajectory.get_speed(1), 0);
}

TEST(GenPOMovingBlockSimulationSolver,
     TrajectoryMissesStopWithoutLongPlatform) {
  // The platform is shorter than the train, so the stop cannot be served
  auto instance = station_instance();
  instance.get_editable_network().change_edge_length(0, 50);
  const SimulationInstance simulation_instance(instance, 100);

  const TrainTrajectory trajectory(simulation_instance, 0, full_speed());
  EXPECT_EQ(trajectory.missed_stops(), 1);
  EXPECT_FALSE(trajectory.get_arrival_times().at(0).has_value());

  const TrainTrajectorySet trajectories(
      simulation_instance, RoutingSolutionSet{.solutions = {full_speed()}});
  const auto scores = compute_scores(simulation_instance, trajectories);
  EXPECT_EQ(scores.stop_scores, std::vector<size_t>({1}));
  EXPECT_FALSE(scores.is_feasible());
}

TEST(GenPOMovingBlockSimulationSolver, CollisionPenalty) {
  // The second train follows the first one at 10 m/s. Moving block allows it
  // to enter once the rear of the first one is a braking distance of 50 m
  // away, i.e., at 15. Since the reservations cover the movement until the
  // next time step, they only fit from 16.
  const auto penalty = [](double second_entry) {
    const auto               instance = one_edge_instance({0, second_entry});
    const SimulationInstance simulation_instance(instance, 100);
    const TrainTrajectorySet trajectories(
        simulation_instance,
        RoutingSolutionSet{.solutions = {full_speed(), full_speed()}});
    return collision_penalty(simulation_instance, trajectories);
  };
  EXPECT_GT(penalty(0), 0);
  EXPECT_GT(penalty(15), 0);
  EXPECT_EQ(penalty(16), 0);
  EXPECT_EQ(penalty(30), 0);

  // A train without trajectory does not conflict
  const auto               instance = one_edge_instance({0, 0});
  const SimulationInstance simulation_instance(instance, 100);
  TrainTrajectorySet       trajectories(2);
  trajectories.insert_or_assign(
      TrainTrajectory(simulation_instance, 1, full_speed()));
  EXPECT_EQ(collision_penalty(simulation_instance, trajectories), 0);
}

TEST(GenPOMovingBlockSimulationSolver, Scores) {
  // The second train enters too early, and the first one cannot leave within
  // 50 s of delay if it drives at 1 m/s
  const auto               instance = one_edge_instance({0, 0});
  const SimulationInstance simulation_instance(instance, 50);
  const TrainTrajectorySet trajectories(
      simulation_instance,
      RoutingSolutionSet{.solutions = {{.v_targets = {.targets = {{0, 1.0}}},
                                        .switch_directions = {}},
                                       full_speed()}});
  const auto scores = compute_scores(simulation_instance, trajectories);
  EXPECT_GT(scores.collision_score, 0);
  ASSERT_EQ(scores.destination_scores.size(), 2);
  EXPECT_GT(scores.destination_scores.at(0), 1);
  EXPECT_LT(scores.destination_scores.at(0), 2);
  EXPECT_EQ(scores.destination_scores.at(1), 0);
  EXPECT_FALSE(scores.is_feasible());
  // The first train counts as leaving at the end of the simulation, the
  // second one leaves on time
  EXPECT_DOUBLE_EQ(scores.objective, 50);
  EXPECT_GT(scores.get_score(),
            simulation_instance.get_objective_upper_bound());

  // A train without trajectory counts as leaving on time, as during the greedy
  // construction
  TrainTrajectorySet second_only(2);
  second_only.insert_or_assign(
      TrainTrajectory(simulation_instance, 1, full_speed()));
  const auto second_only_scores =
      compute_scores(simulation_instance, second_only);
  EXPECT_TRUE(second_only_scores.is_feasible());
  EXPECT_DOUBLE_EQ(second_only_scores.objective, 0);
  EXPECT_DOUBLE_EQ(second_only_scores.get_score(), 0);
}

TEST(GenPOMovingBlockSimulationSolver, SearchMethodToString) {
  EXPECT_EQ(search_method_to_string(SearchMethod::Random), "Random");
  EXPECT_EQ(search_method_to_string(SearchMethod::RandomLocal), "RandomLocal");
  EXPECT_EQ(search_method_to_string(SearchMethod::Greedy), "Greedy");
  EXPECT_EQ(search_method_to_string(SearchMethod::Grasp), "Grasp");
  EXPECT_EQ(search_method_to_string(SearchMethod::Genetic), "Genetic");
  EXPECT_EQ(search_method_to_string(SearchMethod::GeneticLocal),
            "GeneticLocal");
  // NOLINTBEGIN(clang-analyzer-optin.core.EnumCastOutOfRange)
  EXPECT_THROW((void)search_method_to_string(static_cast<SearchMethod>(255)),
               exceptions::ConsistencyException);
  // NOLINTEND(clang-analyzer-optin.core.EnumCastOutOfRange)
}

TEST(GenPOMovingBlockSimulationSolver, FollowingTrains) {
  for (const auto method : all_search_methods()) {
    SCOPED_TRACE(search_method_to_string(method));
    GenPOMovingBlockSimulationSolver solver(one_edge_instance({0, 20}));
    const auto                       sol =
        solver.solve({.max_exit_delay = 100}, strategy(method), {}, 5, false);
    expect_valid_solution(sol);
  }
}

TEST(GenPOMovingBlockSimulationSolver, Station) {
  for (const auto method : all_search_methods()) {
    SCOPED_TRACE(search_method_to_string(method));
    GenPOMovingBlockSimulationSolver solver(station_instance());
    const auto                       sol =
        solver.solve({.max_exit_delay = 100}, strategy(method), {}, 5, false);
    expect_valid_solution(sol);
  }
}

TEST(GenPOMovingBlockSimulationSolver, GeneralSingleTrackCorridor) {
  // Not every search method finds a feasible solution within the time limit,
  // but every solution that is found has to be valid
  const instances::GeneralPerformanceOptimizationInstance instance(
      "GeneralSingleTrackCorridor3Trains", "gen-po", "./data");
  size_t n_solved = 0;
  for (const auto method : all_search_methods()) {
    SCOPED_TRACE(search_method_to_string(method));
    GenPOMovingBlockSimulationSolver solver(instance);
    const auto sol = solver.solve({}, strategy(method), {}, 10, false);
    if (sol.has_solution()) {
      ++n_solved;
      expect_valid_solution(sol);
    } else {
      EXPECT_EQ(sol.get_status(), SolutionStatus::Timeout);
    }
  }
  EXPECT_GT(n_solved, 0);
}

TEST(GenPOMovingBlockSimulationSolver, RASToy) {
  const instances::GeneralPerformanceOptimizationInstance instance("toy", "ras",
                                                                   "./data");
  for (const auto method : all_search_methods()) {
    SCOPED_TRACE(search_method_to_string(method));
    GenPOMovingBlockSimulationSolver solver(instance);
    const auto sol = solver.solve({}, strategy(method), {}, 10, false);
    expect_valid_solution(sol);
  }
}

TEST(GenPOMovingBlockSimulationSolver, NoSolutionWithinTimeLimit) {
  // The trains cannot be delayed, so they always collide
  GenPOMovingBlockSimulationSolver solver(one_edge_instance({0, 0}));
  const auto sol = solver.solve({.max_exit_delay = 0},
                                strategy(SearchMethod::Greedy), {}, 1, false);
  EXPECT_FALSE(sol.has_solution());
  EXPECT_EQ(sol.get_status(), SolutionStatus::Timeout);
}

TEST(GenPOMovingBlockSimulationSolver, DefaultSettingsOnLoadedInstance) {
  GenPOMovingBlockSimulationSolver solver("GeneralSingleTrackCorridor3Trains",
                                          "gen-po", "./data");
  EXPECT_NO_THROW((void)solver.solve(1, false, false));
}

TEST(GenPOMovingBlockSimulationSolver, RejectsInconsistentInstance) {
  // The service at the station ends after the scheduled exit
  auto instance = station_instance();
  instance.editable_schedule(0).set_exit_time(50);
  GenPOMovingBlockSimulationSolver solver(instance);
  EXPECT_THROW((void)solver.solve({}, {}, {}, 1, false),
               exceptions::ConsistencyException);
}

TEST(GenPOMovingBlockSimulationSolver, GeneticSearchIsReproducible) {
  const auto               instance = one_edge_instance({0, 20});
  const SimulationInstance simulation_instance(instance, 100);
  const GeneticParams      params{.population = 10, .gen_max = 3, .n_elite = 2};
  RoutingSolver            first(simulation_instance, 42);
  RoutingSolver            second(simulation_instance, 42);

  const auto result_1 = first.genetic_search(params, false, {});
  const auto result_2 = second.genetic_search(params, false, {});
  EXPECT_DOUBLE_EQ(result_1.get_score_set().get_score(),
                   result_2.get_score_set().get_score());
  const auto& solutions_1 = result_1.get_solutions().solutions;
  const auto& solutions_2 = result_2.get_solutions().solutions;
  ASSERT_EQ(solutions_1.size(), solutions_2.size());
  for (size_t tr = 0; tr < solutions_1.size(); ++tr) {
    EXPECT_EQ(solutions_1.at(tr).switch_directions,
              solutions_2.at(tr).switch_directions);
    EXPECT_EQ(solutions_1.at(tr).v_targets.targets,
              solutions_2.at(tr).v_targets.targets);
  }
}

TEST(GenPOMovingBlockSimulationSolver, RejectsInvalidSearchParameters) {
  const auto               instance = one_edge_instance({0});
  const SimulationInstance simulation_instance(instance, 50);
  RoutingSolver            solver(simulation_instance, 42);
  const SearchLimits limits{.max_stall_time = std::chrono::milliseconds(10)};

  // With these, the local search might not terminate
  for (const auto& params : {LocalParams{.abort_sampling_range_fraction = 0},
                             LocalParams{.contraction_coeff = 1}}) {
    EXPECT_THROW((void)solver.random_local_search(params, limits),
                 exceptions::InvalidInputException);
  }
  // openGA cannot handle these
  for (const auto& params : {GeneticParams{.population = 5, .n_elite = 6},
                             GeneticParams{.xover_frac = 0},
                             GeneticParams{.population = 1, .n_elite = 0}}) {
    EXPECT_THROW((void)solver.genetic_search(params, false, limits),
                 exceptions::InvalidInputException);
  }
  // A population of one is fine without crossovers
  EXPECT_NO_THROW((void)solver.genetic_search(
      {.population = 1, .gen_max = 2, .n_elite = 0, .xover_frac = 0.4}, false,
      limits));
}

TEST(GenPOMovingBlockSimulationSolver, LocalSearchTerminatesForSubnormalRange) {
  // Rounding keeps 0.9 * 2 * denorm_min at 2 * denorm_min, so the sampling
  // range must still contract to the abort fraction after the first candidate
  const auto               instance = one_edge_instance({0});
  const SimulationInstance simulation_instance(instance, 50);
  RoutingSolver            solver(simulation_instance, 42);
  const auto               rnd  = [] { return 0.5; };
  constexpr auto           tiny = std::numeric_limits<double>::denorm_min();
  const LocalParams        params{.start_sampling_range_fraction = 2 * tiny,
                                  .abort_sampling_range_fraction = tiny,
                                  .contraction_coeff             = 0.9};

  (void)solver.local_search(
      random_routing_solution_set(simulation_instance, rnd), params, {}, rnd);
  EXPECT_EQ(solver.get_evaluations(), 2);
}

TEST(GenPOMovingBlockSimulationSolver, NeedsTimeLimitOrStallTime) {
  GenPOMovingBlockSimulationSolver solver(one_edge_instance({0}));
  EXPECT_THROW((void)solver.solve({}, {.max_stall_time = 0}, {}, -1, false),
               exceptions::InvalidInputException);
}

// NOLINTEND
// (clang-analyzer-deadcode.DeadStores,misc-const-correctness,clang-diagnostic-unused-result)
