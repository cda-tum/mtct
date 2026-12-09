#include "solver/astar-based/GenPOMovingBlockAStarSolver.hpp"

#include "CustomExceptions.hpp"
#include "Definitions.hpp"
#include "EOMHelper.hpp"
#include "plog/Log.h"
#include "probleminstances/GeneralPerformanceOptimizationInstance.hpp"
#include "simulator/EventSimulator.hpp"
#include "simulator/GeneralSimulator.hpp"
#include "simulator/GreedyHeuristic.hpp"
#include "simulator/GreedySimulator.hpp"
#include "solver/GeneralSolver.hpp"
#include "solver/astar-based/CompletionHeuristic.hpp"

#include <algorithm>
#include <cassert>
#include <chrono>
#include <cstddef>
#include <iterator>
#include <memory>
#include <optional>
#include <ranges>
#include <unordered_map>
#include <utility>
#include <vector>

namespace {
std::unique_ptr<cda_rail::simulator::GeneralSimulator> make_simulator(
    cda_rail::simulator::SimulatorType                                 type,
    cda_rail::instances::GeneralPerformanceOptimizationInstance const& instance,
    std::vector<cda_rail::index_set> ttd_sections) {
  switch (type) {
  case cda_rail::simulator::SimulatorType::Greedy:
    return std::make_unique<cda_rail::simulator::GreedySimulator>(
        instance, std::move(ttd_sections));
  case cda_rail::simulator::SimulatorType::EventBased:
    return std::make_unique<cda_rail::simulator::EventSimulator>(
        instance, std::move(ttd_sections));
  }
  throw cda_rail::exceptions::ConsistencyException("Unknown simulator type");
}
} // namespace

// --------------------
// SOLVE
// --------------------

// NOLINTBEGIN
// (cppcoreguidelines-pro-type-reinterpret-cast,readability-inconsistent-ifelse-braces)
cda_rail::instances::SolGeneralPerformanceOptimizationInstance
cda_rail::solver::astar_based::GenPOMovingBlockAStarSolver::solve(
    const cda_rail::solver::astar_based::ModelDetailMBAStar& model_detail_input,
    const cda_rail::solver::astar_based::SolverStrategyMBAStar&
                                                     solver_strategy_input,
    const cda_rail::solver::GeneralSolutionSettings& solution_settings_input,
    int time_limit, bool debug_input, bool overwrite_severity) {
  this->solve_init_general(debug_input, overwrite_severity);

  if (!get_instance().check_consistency(false)) {
    throw cda_rail::exceptions::ConsistencyException(
        "Instance is inconsistent.");
  }

  cda_rail::exceptions::throw_if_less_than(solver_strategy_input.a_star_weight,
                                           1.0, "A* weight");

  // As the moving block MIP, the search runs on separated station tracks, so
  // that a train can also stop within a long platform, while the solution
  // refers to the original instance, which is restored on every exit path
  const instances::StopDiscretization stop_discretization(m_instance);

  const auto ttd_sections =
      get_instance().get_const_network().unbreakable_sections();
  const auto simulator = make_simulator(model_detail_input.simulator_type,
                                        get_instance(), ttd_sections);
  // Only the greedy simulator decides orders first come, first served, the
  // result of which the search simulates with its own simulator anyway
  const auto completion_simulator =
      solver_strategy_input.completion_interval > 0
          ? make_simulator(simulator::SimulatorType::Greedy, get_instance(),
                           ttd_sections)
          : nullptr;
  int completions_attempted{0};
  int completions_found{0};
  int completions_infeasible{0};

  // Every explored state with the iteration in which it was found
  std::unordered_map<simulator::SimulatorState, size_t> explored_states;

  MinPriorityQueue pq;
  int              state_reexplorations{0};
  int              states_simulated{0};
  double           max_edge_cost{-INF};
  double           min_edge_cost{INF};
  double           max_heuristic_inconsistency{0.0};

  cda_rail::instances::SolGeneralPerformanceOptimizationInstance sol_object(
      stop_discretization.original());

  sol_object.reset_routes();

  m_model_created =
      std::chrono::high_resolution_clock::now(); // Start model creation timer

  auto const sum_of_exit = get_instance().sum_of_weighted_exit_times();

  PLOGD << "Sum of (weighted) exit times = " << sum_of_exit;

  // The search counts the weighted exit times rather than the exit delays,
  // where a train on a partial route leaves when it reaches the end of its
  // route, since the partial states and the heuristic rely on these actual
  // times. Its state values hence exceed the objective by the constant sum of
  // the weighted scheduled exit times, which does not affect the search and is
  // subtracted whenever a value is reported.
  const auto state_value =
      [this, sum_of_exit](const simulator::SimulatorResults& results) {
        return simulator::objective_val(get_instance(), results.exit_times,
                                        results.stop_times) +
               sum_of_exit;
      };
  const auto reported = [sum_of_exit](double value) {
    return value - sum_of_exit;
  };

  PLOGI << "Starting A* search";

  // const auto [init_feas, init_exit_times, init_braking, init_headways] =
  const auto init_simulator_result = simulator->simulate(
      model_detail_input.dt, model_detail_input.late_entry_possible,
      model_detail_input.limit_speed_by_leaving_edges, false,
      !solver_strategy_input.time_aware_state_transitions);
  states_simulated++;
  const auto init_state = simulator->get_simulator_state();
  const auto init_obj   = state_value(init_simulator_result);
  const auto [init_heuristic_feas, init_heuristic_val] =
      simulator::full_greedy_heuristic(
          solver_strategy_input.remaining_time_heuristic_type, get_instance(),
          init_state, init_simulator_result,
          solver_strategy_input.consider_earliest_exit);

  PLOGD << "Initial state: final = "
        << (simulator->is_final_state() ? "yes" : "no")
        << ", objective = " << reported(init_obj)
        << ", heuristic = " << init_heuristic_val
        << ", total = " << reported(init_obj + init_heuristic_val)
        << ", total weighted = "
        << reported(init_obj +
                    (solver_strategy_input.a_star_weight * init_heuristic_val))
        << ", heuristic feasibility = "
        << (init_heuristic_feas ? "feasible" : "infeasible");

  if (init_simulator_result.success && init_heuristic_feas) {
    pq.push(
        {init_obj, init_heuristic_val,
         init_obj + solver_strategy_input.a_star_weight * init_heuristic_val,
         init_obj + init_heuristic_val, simulator->is_final_state(), init_state,
         init_simulator_result});
    explored_states.emplace(init_state, 0);
  }

  size_t                    iteration = 0;
  double                    best_obj  = cda_rail::INF;
  simulator::SimulatorState best_state;

  // A* iteration
  while (!pq.empty()) {
    // If timeout is reached break the loop
    if (time_limit > 0) {
      const auto now = std::chrono::high_resolution_clock::now();
      const auto elapsed =
          std::chrono::duration_cast<std::chrono::seconds>(now - m_start)
              .count();
      if (elapsed >= time_limit) {
        PLOGD << "Timeout reached after " << elapsed
              << " seconds, stopping search.";
        if (!sol_object.has_solution()) {
          sol_object.set_status(cda_rail::SolutionStatus::Timeout);
        }
        break;
      }
    }

    iteration++;

    const auto current_state_objective_pair = pq.top();
    pq.pop();

    if (iteration % DEBUG_LOGGING_RATE == 0) {
      PLOGD << "----------------------------";
      PLOGD << "Iteration " << iteration << ", queue size: " << pq.size();
      PLOGD << "Best objective so far: " << reported(best_obj);
      PLOGD << "Current lower bound (only proven if weight = 1): "
            << reported(current_state_objective_pair.unweighted_state_value);
    } else {
      PLOGV << "----------------------------";
      PLOGV << "Iteration " << iteration << ", queue size: " << pq.size();
      PLOGV << "Best objective so far: " << reported(best_obj);
      PLOGV << "Current lower bound (only proven if weight = 1): "
            << reported(current_state_objective_pair.unweighted_state_value);
    }

    if (current_state_objective_pair.is_final_state) {
      PLOGD << "Optimal solution found, obj = "
            << reported(current_state_objective_pair.simulated_objective_val)
            << ", after " << iteration << " iterations, "
            << std::chrono::duration_cast<std::chrono::seconds>(
                   std::chrono::high_resolution_clock::now() - m_start)
                   .count()
            << " seconds.";
      best_obj   = current_state_objective_pair.simulated_objective_val;
      best_state = current_state_objective_pair.state;
      sol_object.set_solution_found();
      sol_object.set_status(cda_rail::SolutionStatus::Optimal);
      break;
    }

    auto next_states_set =
        next_states(current_state_objective_pair.state,
                    current_state_objective_pair.results, model_detail_input,
                    solver_strategy_input, &get_instance(), ttd_sections);
    PLOGV << "Found " << next_states_set.size() << " next states.";

    // The completed state, if any, is the last successor
    bool completed = false;
    if (completion_simulator != nullptr &&
        (iteration - 1) % solver_strategy_input.completion_interval == 0) {
      completions_attempted++;
      auto completed_state = complete_state(
          *completion_simulator, current_state_objective_pair.state,
          model_detail_input.dt, model_detail_input.late_entry_possible,
          model_detail_input.limit_speed_by_leaving_edges);
      completed = completed_state.has_value();
      if (completed) {
        completions_found++;
      }
      PLOGD << "Completion " << completions_attempted << " in iteration "
            << iteration << (completed ? " found" : " found no")
            << " final state.";
      if (completed) {
        next_states_set.emplace_back(std::move(completed_state.value()));
      }
    }

    size_t i = 0;
    for (const auto& s : next_states_set) {
      i++;
      const bool is_completion = completed && i == next_states_set.size();
      PLOGV << "Processing next state " << i << "/" << next_states_set.size();
      if (const auto explored = explored_states.find(s);
          explored != explored_states.end()) {
        PLOGV << "State already explored, skipping.";
        // The successors can contain a state twice, e.g., if two path
        // extensions share the edges up to a stop, which is no reexploration
        if (explored->second != iteration) {
          state_reexplorations++;
        }
        continue;
      }
      simulator->set_simulator_state(s);

      const auto sim_res = simulator->simulate(
          model_detail_input.dt, model_detail_input.late_entry_possible,
          model_detail_input.limit_speed_by_leaving_edges, false,
          !solver_strategy_input.time_aware_state_transitions);
      states_simulated++;
      if (!sim_res.success) {
        PLOGV << "State is infeasible, skipping.";
        if (is_completion) {
          completions_infeasible++;
          PLOGD << "The completed state is infeasible for the simulator of "
                   "the search.";
        }
        continue;
      }
      const auto obj = state_value(sim_res);
      const auto [heuristic_feas, heuristic_val] =
          simulator::full_greedy_heuristic(
              solver_strategy_input.remaining_time_heuristic_type,
              get_instance(), s, sim_res,
              solver_strategy_input.consider_earliest_exit);
      const auto new_obj =
          obj + solver_strategy_input.a_star_weight * heuristic_val;
      const auto new_unweighted_obj = obj + heuristic_val;
      const auto final              = simulator->is_final_state();
      PLOGV << "Objective = " << reported(obj)
            << ", heuristic = " << heuristic_val
            << ", total = " << reported(new_obj) << ", feasibility = "
            << (heuristic_feas ? "feasible" : "infeasible")
            << ", final = " << (final ? "yes" : "no");

      auto const edge_weight =
          obj - current_state_objective_pair.simulated_objective_val;
      auto const heuristic_diff =
          current_state_objective_pair.heuristic_val - heuristic_val;

      // consistent: heuristic_diff <= edge_weight -> heuristic_diff -
      // edge_weight <= 0

      // A completion is no transition of the search
      if (!is_completion) {
        min_edge_cost = std::min(min_edge_cost, edge_weight);
        max_edge_cost = std::max(max_edge_cost, edge_weight);
        max_heuristic_inconsistency =
            std::max(max_heuristic_inconsistency, heuristic_diff - edge_weight);

        round_small_numbers_to_zero_inplace(max_heuristic_inconsistency,
                                            GRB_EPS);
      }

      if (final && new_obj < best_obj) {
        PLOGD << "Explored new best final state"
              << (is_completion ? " by completion" : "")
              << " with objective = " << reported(new_obj) << " after "
              << iteration << " iterations, "
              << std::chrono::duration_cast<std::chrono::seconds>(
                     std::chrono::high_resolution_clock::now() - m_start)
                     .count()
              << " seconds.";
        best_obj   = new_obj;
        best_state = s;
        sol_object.set_solution_found();
        sol_object.set_status(cda_rail::SolutionStatus::Feasible);
      }
      if (heuristic_feas) {
        pq.push({obj, heuristic_val, new_obj, new_unweighted_obj, final, s,
                 sim_res});
        explored_states.emplace(s, iteration);
        PLOGV << "State added to priority queue.";
      }
    }
  }

  m_model_solved =
      std::chrono::high_resolution_clock::now(); // Finished model solving

  PLOGD << "Terminated after " << iteration << " iterations, "
        << states_simulated << " states simulated, " << state_reexplorations
        << " state re-explored, "
        << get_time_difference_in_seconds(m_start, m_model_solved)
        << " seconds.";

  PLOGD << "Min edge cost = " << min_edge_cost
        << ", max edge cost = " << max_edge_cost;
  PLOGD << "Max heuristic inconsistency = " << max_heuristic_inconsistency;
  if (completion_simulator != nullptr) {
    PLOGD << "Completions attempted = " << completions_attempted
          << ", final states found = " << completions_found
          << ", of which infeasible for the simulator of the search = "
          << completions_infeasible;
  }

  PLOGI << "Extracting solution object...";

  if (sol_object.has_solution()) {
    // Add solution data to the solution object

    simulator->set_simulator_state(best_state);

    // Determine trajectories
    const auto final_simulation_result = simulator->simulate(
        model_detail_input.dt, model_detail_input.late_entry_possible,
        model_detail_input.limit_speed_by_leaving_edges, true,
        true); // no partial routes should exist
    if (!final_simulation_result.success) {
      throw cda_rail::exceptions::ConsistencyException(
          "Final trajectory extraction failed for a previously feasible "
          "state.");
    }

    for (size_t tr = 0; tr < get_instance().get_const_train_list().size();
         ++tr) {
      const auto& tr_name = sol_object.get_instance()
                                ->get_const_train_list()
                                .get_train(tr)
                                .get_name();
      const auto& tr_trajectory =
          final_simulation_result.train_trajectories.at(tr);
      const auto& tr_edges = best_state.train_edges.at(tr);

      if (tr_edges.empty()) {
        throw std::runtime_error("Empty train edge list for train " + tr_name);
      }
      sol_object.add_empty_route(tr_name);
      // As the moving block MIP, the original edges of the separated ones
      for (const auto e :
           get_instance().get_const_network().get_old_path(tr_edges)) {
        sol_object.push_back_edge_to_route(tr_name, e);
      }
      for (const auto& [time, posvel] : tr_trajectory) {
        sol_object.add_train_pos(tr_name, time, posvel.pos);
        sol_object.add_train_speed(tr_name, time, posvel.vel);
      }
    }
    sol_object.set_exit_times(final_simulation_result.exit_times);
    // The simulator reports when the trains reach their stops
    sol_object.set_stop_times(
        get_instance().service_start_times(final_simulation_result.stop_times));
    // Evaluated directly rather than as reported(best_obj), which would carry
    // the rounding error of the large constant
    sol_object.set_obj(simulator::objective_val(
        get_instance(), final_simulation_result.exit_times,
        final_simulation_result.stop_times));
  }

  if (pq.empty() && !sol_object.has_solution()) {
    sol_object.set_status(cda_rail::SolutionStatus::Infeasible);
  }

  if (sol_object.get_status() == cda_rail::SolutionStatus::Optimal) {
    assert(init_obj <= best_obj);
    auto const obj_diff = best_obj - init_obj;
    sol_object.set_lower_bound(
        reported(init_obj + (obj_diff / solver_strategy_input.a_star_weight)));
    PLOGD << "Lower bound (w-approximation) = " << sol_object.get_lower_bound();
  }
  if (sol_object.has_solution() && pq.empty()) {
    PLOGD << "No states left in priority queue, hence optimal.";
    sol_object.set_lower_bound(sol_object.get_obj());
  }
  if (!pq.empty()) {
    double lowest_unweighted_diff_bound =
        sol_object.has_solution() ? best_obj - init_obj : INF;
    assert(lowest_unweighted_diff_bound >= 0);
    bool cont = true;
    while (cont && !pq.empty()) {
      auto const tmp_val2 = pq.top();
      lowest_unweighted_diff_bound =
          std::min(lowest_unweighted_diff_bound,
                   tmp_val2.unweighted_state_value - init_obj);
      if ((tmp_val2.state_value - init_obj) /
              solver_strategy_input.a_star_weight >=
          lowest_unweighted_diff_bound) {
        // Let x'/h' be any other value and heuristic
        // Let x/h be the current value and heuristic
        // other_val = x' + h' >= (x' + wh')/w >= (pq sorted) (x + wh)/w
        cont = false;
      }
      pq.pop();
    }

    PLOGD << "Lowest unweighted difference bound = "
          << lowest_unweighted_diff_bound;
    PLOGD << "Lower bound by remaining priority queue: "
          << reported(init_obj + lowest_unweighted_diff_bound);
    sol_object.set_lower_bound(
        std::max(sol_object.get_lower_bound(),
                 reported(init_obj + lowest_unweighted_diff_bound)));
  }

  if (std::abs(sol_object.get_lower_bound() - sol_object.get_obj()) < GRB_EPS) {
    sol_object.set_lower_bound(sol_object.get_obj());
  }

  if (sol_object.has_solution()) {
    if (sol_object.get_lower_bound() >= sol_object.get_obj()) {
      sol_object.set_status(cda_rail::SolutionStatus::Optimal);
    } else {
      sol_object.set_status(cda_rail::SolutionStatus::Feasible);
    }
  }

  PLOGI << "DONE! Solution extracted.";

  switch (sol_object.get_status()) {
  case cda_rail::SolutionStatus::Optimal:
    PLOGI << "Found optimal solution with objective " << sol_object.get_obj();
    break;
  case cda_rail::SolutionStatus::Feasible:
    PLOGI << "Found feasible solution with objective " << sol_object.get_obj();
    break;
  case cda_rail::SolutionStatus::Infeasible:
    PLOGI << "Problem is infeasible";
    break;
  case cda_rail::SolutionStatus::Timeout:
    PLOGI << "Search terminated due to timeout.";
    break;
  default:
    PLOGW << "Unknown solution status encountered.";
    break;
  }

  export_general_solution(
      sol_object, solution_settings_input,
      {
          .bool_data = {{"late_entry_possible",
                         model_detail_input.late_entry_possible},
                        {"limit_speed_by_leaving_edges",
                         model_detail_input.limit_speed_by_leaving_edges},
                        {"consider_earliest_exit",
                         solver_strategy_input.consider_earliest_exit},
                        {"time_aware_state_transitions",
                         solver_strategy_input.time_aware_state_transitions}},
          .integer_data = {{"iterations", iteration},
                           {"states_simulated", states_simulated},
                           {"state_reexplorations", state_reexplorations},
                           {"time_limit", time_limit},
                           {"completion_interval",
                            solver_strategy_input.completion_interval},
                           {"completions_attempted", completions_attempted},
                           {"completions_found", completions_found},
                           {"completions_infeasible", completions_infeasible}},
          .double_data  = {{"time_step", model_detail_input.dt},
                           {"a_star_weight",
                            solver_strategy_input.a_star_weight},
                           {"weighted_exit_times", sum_of_exit},
                           {"min_edge_cost", min_edge_cost},
                           {"max_edge_cost", max_edge_cost},
                           {"max_heuristic_inconsistency",
                            max_heuristic_inconsistency}},
          .string_data =
              {{"simulator", simulator::simulator_type_to_string(
                                 model_detail_input.simulator_type)},
               {"remaining_time_heuristic",
                simulator::remaining_time_heuristic_type_to_string(
                    solver_strategy_input.remaining_time_heuristic_type)},
               {"next_state_strategy",
                next_state_strategy_to_string(
                    solver_strategy_input.next_state_strategy)},
               {"parameter_identifier",
                solution_settings_input.parameter_identifier.value_or("")}},
      });

  return sol_object;
}
// NOLINTEND
// (cppcoreguidelines-pro-type-reinterpret-cast,readability-inconsistent-ifelse-braces)

// -----------------------
// PRIVATE HELPER
// ----------------------

cda_rail::index_set cda_rail::solver::astar_based::GenPOMovingBlockAStarSolver::
    get_all_trains_for_state_transition(
        simulator::SimulatorState const& simulator_state,
        instances::GeneralPerformanceOptimizationInstance const* instance) {
  // All trains whose last edge is not their exit edge
  index_set trains;
  std::ranges::copy_if(
      std::views::iota(size_t{0}, instance->get_const_train_list().size()),
      std::inserter(trains, trains.end()),
      [&simulator_state, &instance](size_t const tr) {
        return simulator_state.train_edges.at(tr).empty() ||
               (instance->get_const_network()
                    .get_edge(simulator_state.train_edges.at(tr).back())
                    .target !=
                instance->get_const_schedule(tr).get_exit_vertex());
      });
  return trains;
}

cda_rail::index_set cda_rail::solver::astar_based::GenPOMovingBlockAStarSolver::
    get_next_time_aware_train(
        simulator::SimulatorState const&   simulator_state,
        simulator::SimulatorResults const& simulator_result,
        instances::GeneralPerformanceOptimizationInstance const* instance) {
  struct Candidate {
    size_t train;
    double time;
    double weight;
    bool   is_on_network;
  };

  auto const candidate_for = [&simulator_state, &simulator_result, &instance](
                                 size_t const tr) -> std::optional<Candidate> {
    auto const& train_edges = simulator_state.train_edges.at(tr);
    auto const  weight      = instance->get_train_weight(tr);

    if (train_edges.empty()) {
      return Candidate{
          .train         = tr,
          .time          = instance->get_const_schedule(tr).get_entry_time(),
          .weight        = weight,
          .is_on_network = false,
      };
    }

    auto const exit_vertex = instance->get_const_schedule(tr).get_exit_vertex();
    auto const current_vertex =
        instance->get_const_network().get_edge(train_edges.back()).target;
    if (current_vertex == exit_vertex) {
      return std::nullopt;
    }

    return Candidate{
        .train         = tr,
        .time          = simulator_result.exit_times.at(tr),
        .weight        = weight,
        .is_on_network = true,
    };
  };

  auto const is_better = [](Candidate const& candidate,
                            Candidate const& incumbent) {
    if (candidate.time != incumbent.time) {
      return candidate.time < incumbent.time;
    }
    if (candidate.weight != incumbent.weight) {
      return candidate.weight > incumbent.weight;
    }
    return candidate.is_on_network && !incumbent.is_on_network;
  };

  std::vector<Candidate> candidates;
  for (auto const tr :
       std::views::iota(size_t{0}, instance->get_const_train_list().size())) {
    if (auto const candidate = candidate_for(tr); candidate.has_value()) {
      candidates.emplace_back(candidate.value());
    }
  }

  if (candidates.empty()) {
    return index_set{};
  }

  auto const best = std::ranges::min_element(
      candidates, [&is_better](Candidate const& lhs, Candidate const& rhs) {
        return is_better(lhs, rhs);
      });
  return {best->train};
}

cda_rail::index_set cda_rail::solver::astar_based::GenPOMovingBlockAStarSolver::
    get_relevant_trains_for_state_transition(
        simulator::SimulatorState const&   simulator_state,
        simulator::SimulatorResults const& simulator_result,
        instances::GeneralPerformanceOptimizationInstance const* instance,
        SolverStrategyMBAStar const& solver_strategy) {
  return solver_strategy.time_aware_state_transitions
             ? get_next_time_aware_train(simulator_state, simulator_result,
                                         instance)
             : get_all_trains_for_state_transition(simulator_state, instance);
}

std::vector<cda_rail::index_vector>
cda_rail::solver::astar_based::GenPOMovingBlockAStarSolver::get_entry_paths(
    size_t                                                   tr,
    instances::GeneralPerformanceOptimizationInstance const* instance) {
  const auto& tr_schedule = instance->get_const_schedule(tr);
  const auto& tr_obj      = instance->get_const_train_list().get_train(tr);
  return instance->get_const_network().all_paths_of_length_starting_in_vertex(
      tr_schedule.get_entry_vertex(),
      cda_rail::braking_distance(tr_schedule.get_initial_velocity(),
                                 tr_obj.get_deceleration()),
      tr_schedule.get_exit_vertex(), {}, true);
}

std::vector<cda_rail::solver::astar_based::GenPOMovingBlockAStarSolver::
                PathExtensionData>
cda_rail::solver::astar_based::GenPOMovingBlockAStarSolver::get_path_extensions(
    size_t tr, simulator::SimulatorState const& simulator_state,
    NextStateStrategy next_state_strategy,
    instances::GeneralPerformanceOptimizationInstance const* instance,
    std::vector<cda_rail::index_set> const&                  ttd_sections) {
  std::vector<PathExtensionData> path_extensions{};

  auto const& tr_edges    = simulator_state.train_edges.at(tr);
  bool const  tr_entering = tr_edges.empty();

  if (tr_entering) {
    const auto entry_paths = get_entry_paths(tr, instance);
    for (auto const& entry_path : entry_paths) {
      path_extensions.emplace_back(entry_path, entry_path.size() - 1);
    }
  } else {
    auto const& successor_edges =
        instance->get_const_network().get_successors(tr_edges.back());
    for (auto const& successor_edge : successor_edges) {
      path_extensions.emplace_back(cda_rail::index_vector({successor_edge}), 0);
    }
  }

  if (next_state_strategy == NextStateStrategy::SingleEdge) {
    return path_extensions;
  }

  assert(next_state_strategy == NextStateStrategy::NextTTD ||
         next_state_strategy == NextStateStrategy::NextRelevantTTD);

  // For the next TTD strategy, we need to extend the path until the next TTD
  // (multiple options per path possible)
  std::vector<PathExtensionData> extended_path_extensions;
  for (auto const& path_extension : path_extensions) {
    auto const exit_vertex = instance->get_const_schedule(tr).get_exit_vertex();
    if (instance->get_const_network()
            .get_edge(path_extension.path.back())
            .target == exit_vertex) {
      extended_path_extensions.emplace_back(path_extension);
      continue;
    }
    auto const next_ttd_paths =
        instance->get_const_network().all_paths_ending_at_ttd(
            path_extension.path.back(), ttd_sections, exit_vertex,
            next_state_strategy == NextStateStrategy::NextRelevantTTD, true);
    for (auto const& next_ttd_path : next_ttd_paths) {
      PathExtensionData new_path_extension{
          .path = path_extension.path,
          .stop_possible_from_idx_onward =
              path_extension.stop_possible_from_idx_onward,
      };
      new_path_extension.path.insert(new_path_extension.path.end(),
                                     next_ttd_path.begin(),
                                     next_ttd_path.end());
      extended_path_extensions.emplace_back(new_path_extension);
    }
  }
  return extended_path_extensions;
}

cda_rail::solver::astar_based::GenPOMovingBlockAStarSolver::IndexBound
cda_rail::solver::astar_based::GenPOMovingBlockAStarSolver::
    infer_order_insertion_bounds(size_t const                  tr,
                                 cda_rail::index_vector const& prev_order,
                                 cda_rail::index_vector const& next_order,
                                 cda_rail::index_set const&    tr_sharing_path,
                                 bool                          insert_at_end) {
  if (insert_at_end) {
    return {.lb = next_order.size(), .ub = next_order.size()};
  }

  // Get position of tr in prev_order
  size_t const tr_idx_in_prev_order =
      std::ranges::find(prev_order, tr) - prev_order.begin();
  assert(tr_idx_in_prev_order < prev_order.size());

  IndexBound retval{.lb = 0, .ub = next_order.size()};
  for (auto const& tr_other : tr_sharing_path) {
    size_t const tr_other_idx_in_prev_order =
        std::ranges::find(prev_order, tr_other) - prev_order.begin();
    size_t const tr_other_idx_in_next_order =
        std::ranges::find(next_order, tr_other) - next_order.begin();

    assert(tr_other_idx_in_prev_order < prev_order.size());
    assert(tr_other_idx_in_next_order < next_order.size());
    assert(tr_idx_in_prev_order != tr_other_idx_in_prev_order);
    if (tr_idx_in_prev_order < tr_other_idx_in_prev_order) {
      // tr travels before tr_other
      retval.ub = std::min(retval.ub, tr_other_idx_in_next_order);
    } else {
      // tr travels after tr_other
      retval.lb = std::max(retval.lb, tr_other_idx_in_next_order + 1);
    }
  }

  return retval;
}

cda_rail::solver::astar_based::GenPOMovingBlockAStarSolver::IndexBound
cda_rail::solver::astar_based::GenPOMovingBlockAStarSolver::
    infer_order_entry_order_bounds(
        size_t tr, cda_rail::index_vector const& entry_order,
        bool late_entry_possible, bool insert_at_end,
        instances::GeneralPerformanceOptimizationInstance const* instance) {
  if (insert_at_end) {
    return {.lb = entry_order.size(), .ub = entry_order.size()};
  }

  IndexBound retval{.lb = 0, .ub = entry_order.size()};
  if (late_entry_possible) {
    return retval;
  }

  auto const& tr_schedule = instance->get_const_schedule(tr);
  for (size_t tr_other_idx = 0; tr_other_idx < entry_order.size();
       ++tr_other_idx) {
    auto const& tr_other_schedule =
        instance->get_const_schedule(entry_order.at(tr_other_idx));
    if (tr_schedule.get_entry_vertex() ==
            tr_other_schedule.get_entry_vertex() &&
        tr_other_schedule.get_entry_time() < tr_schedule.get_entry_time()) {
      retval.lb = std::max(retval.lb, tr_other_idx + 1);
    }
    if (tr_other_schedule.get_entry_time() > tr_schedule.get_entry_time()) {
      retval.ub = std::min(retval.ub, tr_other_idx);
    }
    if (tr_schedule.get_entry_vertex() == tr_other_schedule.get_exit_vertex() &&
        tr_other_schedule.get_exit_time() > tr_schedule.get_entry_time()) {
      retval.ub = std::min(retval.ub, tr_other_idx);
    }
  }
  return retval;
}

std::vector<cda_rail::simulator::SimulatorState> cda_rail::solver::astar_based::
    GenPOMovingBlockAStarSolver::extend_state_by_path_extension(
        size_t tr, simulator::SimulatorState state,
        PathExtensionData const& path_extension_data,
        instances::GeneralPerformanceOptimizationInstance const* instance) {
  if (state.stop_positions.at(tr).size() >=
      instance->get_const_schedule(tr).get_stops().size()) {
    // add entire path_extension_data.path to state.train_edges.at(tr) since no
    // stop left
    state.train_edges.at(tr).insert(state.train_edges.at(tr).end(),
                                    path_extension_data.path.begin(),
                                    path_extension_data.path.end());
    return {state};
  }

  // at least one stop left
  std::vector<cda_rail::simulator::SimulatorState> retval{};
  for (size_t i = 0; i < path_extension_data.path.size(); ++i) {
    state.train_edges.at(tr).emplace_back(path_extension_data.path.at(i));
    if (i >= path_extension_data.stop_possible_from_idx_onward) {
      if (instance->is_route_end_valid_stop_pos(
              tr, state.train_edges.at(tr),
              state.stop_positions.at(tr).size())) {
        retval.emplace_back(state);
        retval.back().stop_positions.at(tr).emplace_back(
            instance->get_const_network().length_of_path(
                state.train_edges.at(tr)));
      }
    }
  }

  if (instance->get_const_network()
          .get_edge(state.train_edges.at(tr).back())
          .target != instance->get_const_schedule(tr).get_exit_vertex()) {
    // only allowed to add edges without stopping if exit vertex is not reached,
    // because some stops are still open
    retval.emplace_back(state);
  }
  return retval;
}

std::vector<cda_rail::simulator::SimulatorState> cda_rail::solver::astar_based::
    GenPOMovingBlockAStarSolver::extend_train_orders_of_state(
        size_t tr, simulator::SimulatorState state,
        const ModelDetailMBAStar&               model_detail_input,
        const SolverStrategyMBAStar&            solver_strategy_input,
        std::vector<cda_rail::index_set> const& ttd_sections,
        instances::GeneralPerformanceOptimizationInstance const* instance) {
  auto const& tr_edges = state.train_edges.at(tr);
  if (tr_edges.empty()) {
    return {state};
  }

  auto const& tr_entry_vertex =
      instance->get_const_schedule(tr).get_entry_vertex();
  auto const tr_entry_order = state.vertex_orders.at(tr_entry_vertex);
  if (std::ranges::contains(tr_entry_order, tr)) {
    return extend_train_orders_of_state_recursive_helper(
        tr, state, solver_strategy_input, ttd_sections, instance,
        tr_entry_order, 0, std::nullopt);
  }

  auto const entry_bounds = infer_order_entry_order_bounds(
      tr, tr_entry_order, model_detail_input.late_entry_possible,
      !solver_strategy_input.time_aware_state_transitions, instance);
  std::vector<cda_rail::simulator::SimulatorState> retval{};
  for (size_t tr_entry_order_idx = entry_bounds.lb;
       tr_entry_order_idx <= entry_bounds.ub; ++tr_entry_order_idx) {
    state.vertex_orders.at(tr_entry_vertex)
        .insert(std::next(state.vertex_orders.at(tr_entry_vertex).begin(),
                          static_cast<std::ptrdiff_t>(tr_entry_order_idx)),
                tr);

    auto const state_extension = extend_train_orders_of_state_recursive_helper(
        tr, state, solver_strategy_input, ttd_sections, instance,
        state.vertex_orders.at(tr_entry_vertex), 0, std::nullopt);
    retval.insert(retval.end(), state_extension.begin(), state_extension.end());

    state.vertex_orders.at(tr_entry_vertex) = tr_entry_order;
  }
  return retval;
}

std::vector<cda_rail::simulator::SimulatorState> cda_rail::solver::astar_based::
    GenPOMovingBlockAStarSolver::extend_train_orders_of_state_recursive_helper(
        size_t tr, simulator::SimulatorState state,
        const SolverStrategyMBAStar&            solver_strategy_input,
        std::vector<cda_rail::index_set> const& ttd_sections,
        instances::GeneralPerformanceOptimizationInstance const* instance,
        cda_rail::index_vector const& prev_order, size_t first_edge_index,
        std::optional<size_t> const& safe_ttd) {
  auto const& tr_edges = state.train_edges.at(tr);
  assert(!tr_edges.empty());

  std::optional<size_t> first_new_ttd_route_edge_idx{};
  std::optional<size_t> last_new_ttd_route_edge_idx{};
  std::optional<size_t> next_ttd_id;
  for (size_t route_edge_idx = first_edge_index;
       route_edge_idx < tr_edges.size(); ++route_edge_idx) {
    auto const& edge_id = tr_edges.at(route_edge_idx);
    auto const& edge_ttd =
        cda_rail::Network::get_ttd_of_edge(edge_id, ttd_sections);
    if (edge_ttd.has_value() &&
        (!safe_ttd.has_value() || edge_ttd.value() != safe_ttd.value())) {
      if (!first_new_ttd_route_edge_idx.has_value()) {
        first_new_ttd_route_edge_idx = route_edge_idx;
        last_new_ttd_route_edge_idx  = route_edge_idx;
        next_ttd_id                  = edge_ttd;
      }
      if (next_ttd_id.has_value() && edge_ttd.value() == next_ttd_id.value()) {
        last_new_ttd_route_edge_idx = route_edge_idx;
      } else {
        break;
      }
    } else if (next_ttd_id.has_value()) {
      break;
    }
  }

  auto const tr_exit_vertex =
      instance->get_const_schedule(tr).get_exit_vertex();
  bool const tr_leaves_network_at_end_of_route =
      instance->get_const_network().get_edge(tr_edges.back()).target ==
      tr_exit_vertex;
  if (!first_new_ttd_route_edge_idx.has_value() &&
      !tr_leaves_network_at_end_of_route) {
    // No new order required -> DONE
    return {state};
  }

  if (next_ttd_id.has_value() &&
      std::ranges::contains(state.ttd_orders.at(next_ttd_id.value()), tr)) {
    // Train already present on TTD, no addition needed

    // NOLINTBEGIN(bugprone-unchecked-optional-access)
    assert(last_new_ttd_route_edge_idx.has_value());
    return extend_train_orders_of_state_recursive_helper(
        tr, state, solver_strategy_input, ttd_sections, instance,
        state.ttd_orders.at(next_ttd_id.value()),
        last_new_ttd_route_edge_idx.value(), next_ttd_id);
    // NOLINTEND(bugprone-unchecked-optional-access)
  }

  auto& next_order_editable = next_ttd_id.has_value()
                                  ? state.ttd_orders.at(next_ttd_id.value())
                                  : state.vertex_orders.at(tr_exit_vertex);
  auto const next_order     = next_order_editable;
  assert(!std::ranges::contains(next_order, tr));

  auto const& subpath = cda_rail::index_vector(
      std::next(tr_edges.begin(),
                static_cast<std::ptrdiff_t>(first_edge_index)),
      std::next(tr_edges.begin(), static_cast<std::ptrdiff_t>(
                                      first_new_ttd_route_edge_idx.value_or(
                                          tr_edges.size() - 1)) +
                                      1));
  auto tr_sharing_subpath = simulator::GeneralSimulator::trains_on_path(
      subpath, state.train_edges, instance->get_const_network(), true);
  tr_sharing_subpath.erase(tr);

  std::vector<simulator::SimulatorState> retval{};
  auto const tr_order_insertion_interval = infer_order_insertion_bounds(
      tr, prev_order, next_order, tr_sharing_subpath,
      !solver_strategy_input.time_aware_state_transitions);
  for (size_t insertion_idx = tr_order_insertion_interval.lb;
       insertion_idx <= tr_order_insertion_interval.ub; ++insertion_idx) {
    next_order_editable.insert(
        std::next(next_order_editable.begin(),
                  static_cast<std::ptrdiff_t>(insertion_idx)),
        tr);
    // NOLINTBEGIN(bugprone-unchecked-optional-access)
    assert(!next_ttd_id.has_value() || last_new_ttd_route_edge_idx.has_value());
    std::vector<simulator::SimulatorState> const state_extensions =
        next_ttd_id.has_value()
            ? extend_train_orders_of_state_recursive_helper(
                  tr, state, solver_strategy_input, ttd_sections, instance,
                  next_order_editable, last_new_ttd_route_edge_idx.value(),
                  next_ttd_id)
            : std::vector<simulator::SimulatorState>({state});
    // NOLINTEND(bugprone-unchecked-optional-access)
    retval.insert(retval.end(), state_extensions.begin(),
                  state_extensions.end());
    next_order_editable = next_order;
  }

  return retval;
}

std::vector<cda_rail::simulator::SimulatorState>
cda_rail::solver::astar_based::GenPOMovingBlockAStarSolver::next_states(
    const simulator::SimulatorState&   simulator_state,
    const simulator::SimulatorResults& simulator_results,
    const ModelDetailMBAStar&          model_detail_input,
    const SolverStrategyMBAStar&       solver_strategy_input,
    instances::GeneralPerformanceOptimizationInstance const* instance,
    std::vector<cda_rail::index_set> const&                  ttd_sections) {
  // Relevant trains
  auto const tr_to_advance = get_relevant_trains_for_state_transition(
      simulator_state, simulator_results, instance, solver_strategy_input);

  // for every train, get next states and combine
  std::vector<simulator::SimulatorState> next_states{};
  for (auto const& tr : tr_to_advance) {
    auto const tr_path_extensions = get_path_extensions(
        tr, simulator_state, solver_strategy_input.next_state_strategy,
        instance, ttd_sections);
    for (auto const& tr_path_extension : tr_path_extensions) {
      auto const tr_path_extended_states = extend_state_by_path_extension(
          tr, simulator_state, tr_path_extension, instance);
      for (auto const& tr_path_extended_state : tr_path_extended_states) {
        auto const tr_extended_paths = extend_train_orders_of_state(
            tr, tr_path_extended_state, model_detail_input,
            solver_strategy_input, ttd_sections, instance);
        next_states.insert(next_states.end(), tr_extended_paths.begin(),
                           tr_extended_paths.end());
      }
    }
  }
  return next_states;
}
