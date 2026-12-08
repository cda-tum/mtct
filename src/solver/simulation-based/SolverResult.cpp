#include "solver/simulation-based/SolverResult.hpp"

#include "solver/simulation-based/RoutingSolution.hpp"
#include "solver/simulation-based/SimulationInstance.hpp"
#include "solver/simulation-based/TrainTrajectory.hpp"
#include "solver/simulation-based/TrainTrajectorySet.hpp"

#include <cstddef>
#include <utility>
#include <vector>

double cda_rail::solver::simulation_based::ScoreSet::get_penalty() const {
  auto penalty = static_cast<double>(collision_score);
  for (const auto score : destination_scores) {
    penalty += score;
  }
  for (const auto score : stop_scores) {
    penalty += static_cast<double>(score);
  }
  return penalty;
}

cda_rail::solver::simulation_based::ScoreSet
cda_rail::solver::simulation_based::compute_scores(
    const SimulationInstance& instance,
    const TrainTrajectorySet& trajectories) {
  const auto& gpoi = instance.get_instance();

  ScoreSet scores{
      .collision_score = collision_penalty(instance, trajectories),
      .penalty_weight  = instance.get_objective_upper_bound() + 1,
  };
  std::vector<double>              exit_times;
  std::vector<std::vector<double>> stop_times;
  for (size_t tr = 0; tr < trajectories.size(); ++tr) {
    const auto& schedule   = gpoi.get_const_schedule(tr);
    const auto& trajectory = trajectories.get_trajectory(tr);
    auto&       tr_stops   = stop_times.emplace_back();
    if (trajectory.has_value()) {
      const auto last_time =
          static_cast<double>(instance.get_last_timestep(tr));
      exit_times.emplace_back(trajectory->get_exit_time(instance).value_or(
          instance.get_latest_exit_time(tr)));
      for (const auto& arrival : trajectory->get_arrival_times()) {
        tr_stops.emplace_back(arrival.value_or(last_time));
      }
      scores.destination_scores.emplace_back(
          trajectory->get_rear_exit_time().has_value()
              ? 0.0
              : 1.0 + trajectory->remaining_route_fraction(instance));
      scores.stop_scores.emplace_back(trajectory->missed_stops());
    } else {
      exit_times.emplace_back(schedule.get_exit_time());
      for (const auto& stop : schedule.get_stops()) {
        tr_stops.emplace_back(stop.get_service_time());
      }
      scores.destination_scores.emplace_back(0.0);
      scores.stop_scores.emplace_back(0);
    }
  }
  scores.objective = gpoi.get_objective_val(exit_times, stop_times);
  return scores;
}

cda_rail::solver::simulation_based::SolverResult::SolverResult(
    const SimulationInstance& instance)
    : m_trajectories(instance.get_instance().get_const_train_list().size()),
      m_scores(compute_scores(instance, m_trajectories)) {
  m_solutions.solutions.resize(m_trajectories.size());
}

cda_rail::solver::simulation_based::SolverResult::SolverResult(
    const SimulationInstance& instance, RoutingSolutionSet solutions)
    : m_solutions(std::move(solutions)), m_trajectories(instance, m_solutions),
      m_scores(compute_scores(instance, m_trajectories)) {}

void cda_rail::solver::simulation_based::SolverResult::insert_or_assign(
    const SimulationInstance& instance, size_t tr, RoutingSolution solution,
    TrainTrajectory trajectory) {
  m_solutions.solutions.at(tr) = std::move(solution);
  m_trajectories.insert_or_assign(std::move(trajectory));
  m_scores = compute_scores(instance, m_trajectories);
}
