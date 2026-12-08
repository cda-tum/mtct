#include "solver/simulation-based/SimulationInstance.hpp"

#include "CustomExceptions.hpp"
#include "Definitions.hpp"
#include "probleminstances/GeneralPerformanceOptimizationInstance.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <optional>
#include <string>
#include <vector>

namespace {
// Tolerance for the lengths of reverse edges, as for positions in
// TrainTrajectorySet
constexpr double LENGTH_TOLERANCE = 1e-6;
} // namespace

cda_rail::solver::simulation_based::SimulationInstance::SimulationInstance(
    const instances::GeneralPerformanceOptimizationInstance& instance,
    double                                                   max_exit_delay)
    : m_instance(instance),
      m_n_switch_vars(instance.get_const_network().number_of_edges()),
      m_section_of_edge(instance.get_const_network().number_of_edges()),
      m_track_of_edge(instance.get_const_network().number_of_edges()) {
  exceptions::throw_if_negative(max_exit_delay, "Maximal exit delay");
  const auto& network    = instance.get_const_network();
  const auto& train_list = instance.get_const_train_list();

  for (size_t tr = 0; tr < train_list.size(); ++tr) {
    const auto& train      = train_list.get_train(tr);
    const auto& schedule   = instance.get_const_schedule(tr);
    const auto  entry_time = schedule.get_entry_time();
    if (std::abs(entry_time - std::round(entry_time)) > EPS || entry_time < 0) {
      throw exceptions::InvalidInputException(
          "The simulation-based search requires integral entry times, but " +
          train.get_name() + " enters at " + std::to_string(entry_time));
    }
    if (schedule.get_initial_velocity() > train.get_max_speed()) {
      throw exceptions::InvalidInputException(
          train.get_name() + " enters with " +
          std::to_string(schedule.get_initial_velocity()) +
          ", which exceeds its maximal speed of " +
          std::to_string(train.get_max_speed()));
    }
    m_usable_edges.emplace_back(instance.edges_used_by_train(tr, false));
    m_last_timesteps.emplace_back(static_cast<size_t>(
        std::floor(schedule.get_exit_time() + max_exit_delay)));
    m_latest_exit_times.emplace_back(
        std::max(static_cast<double>(m_last_timesteps.back()),
                 schedule.get_exit_time()));
  }

  const auto sections = network.unbreakable_sections();
  for (size_t section = 0; section < sections.size(); ++section) {
    for (const auto e : sections.at(section)) {
      m_section_of_edge.at(e) = section;
    }
  }
  for (size_t e = 0; e < network.number_of_edges(); ++e) {
    const auto reverse = network.get_reverse_edge_index(e);
    // The reservations of a track are reflected between its two directions
    if (reverse.has_value() &&
        std::abs(network.get_edge(e).length -
                 network.get_edge(reverse.value()).length) > LENGTH_TOLERANCE) {
      throw exceptions::InvalidInputException(
          "The simulation-based search requires reverse edges of equal "
          "length, but edge " +
          network.get_edge_name(e) + " differs from its reverse edge");
    }
    m_track_of_edge.at(e) = std::min(e, reverse.value_or(e));
  }

  std::vector<double>              exit_times;
  std::vector<std::vector<double>> stop_times;
  for (size_t tr = 0; tr < train_list.size(); ++tr) {
    exit_times.emplace_back(m_latest_exit_times.at(tr));
    stop_times.emplace_back(instance.get_const_schedule(tr).get_stops().size(),
                            static_cast<double>(m_last_timesteps.at(tr)));
  }
  m_objective_upper_bound = instance.get_objective_val(exit_times, stop_times);
}

size_t
cda_rail::solver::simulation_based::SimulationInstance::get_entry_timestep(
    size_t tr) const {
  return static_cast<size_t>(
      std::round(get_instance().get_const_schedule(tr).get_entry_time()));
}
