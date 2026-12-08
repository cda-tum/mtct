#include "solver/simulation-based/GenPOMovingBlockSimulationSolver.hpp"

#include "CustomExceptions.hpp"
#include "Definitions.hpp"
#include "probleminstances/GeneralPerformanceOptimizationInstance.hpp"
#include "solver/GeneralSolver.hpp"
#include "solver/simulation-based/RoutingSolver.hpp"
#include "solver/simulation-based/SimulationInstance.hpp"
#include "solver/simulation-based/SolverResult.hpp"

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <plog/Log.h>
#include <string>
#include <utility>
#include <vector>

cda_rail::instances::SolGeneralPerformanceOptimizationInstance
cda_rail::solver::simulation_based::GenPOMovingBlockSimulationSolver::solve(
    const ModelDetailMBSimulation&    model_detail_input,
    const SolverStrategyMBSimulation& solver_strategy_input,
    const GeneralSolutionSettings& solution_settings_input, int time_limit,
    bool debug_input, bool overwrite_severity) {
  // NOLINTBEGIN(cppcoreguidelines-pro-type-reinterpret-cast,readability-inconsistent-ifelse-braces)
  this->solve_init_general(debug_input, overwrite_severity);

  if (!get_instance().check_consistency(false)) {
    throw exceptions::ConsistencyException("Instance is inconsistent.");
  }

  // Rejects an unknown search method before anything else
  const auto method_name =
      search_method_to_string(solver_strategy_input.search_method);
  const SimulationInstance simulation_instance(
      get_instance(), model_detail_input.max_exit_delay);
  const auto seed = solver_strategy_input.seed.value_or(static_cast<uint32_t>(
      std::chrono::high_resolution_clock::now().time_since_epoch().count()));
  RoutingSolver routing_solver(simulation_instance, seed);

  SearchLimits limits;
  if (time_limit > 0) {
    limits.deadline =
        std::chrono::steady_clock::now() + std::chrono::seconds(time_limit);
  }
  if (solver_strategy_input.max_stall_time > 0) {
    limits.max_stall_time =
        std::chrono::seconds(solver_strategy_input.max_stall_time);
  }

  m_model_created = std::chrono::high_resolution_clock::now();
  PLOGI << "Starting " << method_name << " search with seed " << seed;

  const auto result = [&] {
    switch (solver_strategy_input.search_method) {
    case SearchMethod::Random:
      return routing_solver.random_search(limits);
    case SearchMethod::RandomLocal:
      return routing_solver.random_local_search(
          solver_strategy_input.local_params, limits);
    case SearchMethod::Greedy:
      return routing_solver.greedy_search(solver_strategy_input.greedy_params,
                                          limits);
    case SearchMethod::Grasp:
      return routing_solver.grasp_search(solver_strategy_input.greedy_params,
                                         solver_strategy_input.local_params,
                                         limits);
    case SearchMethod::Genetic:
      return routing_solver.genetic_search(solver_strategy_input.genetic_params,
                                           false, limits);
    case SearchMethod::GeneticLocal:
      return routing_solver.genetic_search(solver_strategy_input.genetic_params,
                                           true, limits);
    }
    // search_method_to_string has rejected every other value
    std::unreachable();
  }();
  m_model_solved = std::chrono::high_resolution_clock::now();

  const auto& scores = result.get_score_set();
  PLOGI << "Search finished after " << routing_solver.get_evaluations()
        << " evaluations with score " << scores.get_score() << ", objective "
        << scores.objective << ", and penalty " << scores.get_penalty();

  instances::SolGeneralPerformanceOptimizationInstance sol_object(
      get_instance());
  sol_object.reset_routes();
  if (scores.is_feasible()) {
    const auto&                      trajectories = result.get_trajectories();
    std::vector<double>              exit_times;
    std::vector<std::vector<double>> arrival_times;
    // Without any penalty, every train has left and reached all its stops
    // NOLINTBEGIN(bugprone-unchecked-optional-access)
    for (size_t tr = 0; tr < trajectories.size(); ++tr) {
      const auto& trajectory = trajectories.get_trajectory(tr).value();
      trajectory.add_to_solution(simulation_instance, sol_object);
      exit_times.emplace_back(
          trajectory.get_exit_time(simulation_instance).value());
      auto& tr_arrivals = arrival_times.emplace_back();
      for (const auto& arrival : trajectory.get_arrival_times()) {
        tr_arrivals.emplace_back(arrival.value());
      }
    }
    // NOLINTEND(bugprone-unchecked-optional-access)
    sol_object.set_exit_times(exit_times);
    sol_object.set_stop_times(
        get_instance().service_start_times(arrival_times));
    sol_object.set_obj(
        get_instance().get_objective_val(exit_times, arrival_times));
    sol_object.set_lower_bound(0);
    sol_object.set_solution_found();
    sol_object.set_status(SolutionStatus::Feasible);
    PLOGI << "Found feasible solution with objective " << sol_object.get_obj();
  } else {
    sol_object.set_status(SolutionStatus::Timeout);
    PLOGI << "No feasible solution found.";
  }

  const auto evaluations = static_cast<int>(routing_solver.get_evaluations());
  export_general_solution(
      sol_object, solution_settings_input,
      {
          .integer_data =
              {
                  {"time_limit", time_limit},
                  {"max_stall_time", solver_strategy_input.max_stall_time},
                  {"evaluations", evaluations},
              },
          .double_data =
              {
                  {"max_exit_delay", model_detail_input.max_exit_delay},
                  {"best_score", scores.get_score()},
                  {"best_penalty", scores.get_penalty()},
              },
          .string_data =
              {
                  {"search_method", method_name},
                  {"seed", std::to_string(seed)},
              },
      });

  return sol_object;
  // NOLINTEND(cppcoreguidelines-pro-type-reinterpret-cast,readability-inconsistent-ifelse-braces)
}
