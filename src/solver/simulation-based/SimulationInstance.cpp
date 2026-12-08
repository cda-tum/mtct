#include "solver/simulation-based/SimulationInstance.hpp"

#include "CustomExceptions.hpp"
#include "probleminstances/GeneralPerformanceOptimizationInstance.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <optional>
#include <string>
#include <vector>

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
    if (entry_time != std::floor(entry_time) || entry_time < 0) {
      throw exceptions::InvalidInputException(
          "The simulation-based search requires integral entry times, but " +
          train.get_name() + " enters at " + std::to_string(entry_time));
    }
    m_usable_edges.emplace_back(instance.edges_used_by_train(tr, false));
    m_last_timesteps.emplace_back(static_cast<size_t>(
        std::floor(schedule.get_exit_time() + max_exit_delay)));
  }

  const auto sections = network.unbreakable_sections();
  for (size_t section = 0; section < sections.size(); ++section) {
    for (const auto e : sections.at(section)) {
      m_section_of_edge.at(e) = section;
    }
  }
  for (size_t e = 0; e < network.number_of_edges(); ++e) {
    m_track_of_edge.at(e) =
        std::min(e, network.get_reverse_edge_index(e).value_or(e));
  }

  std::vector<double>              exit_times;
  std::vector<std::vector<double>> stop_times;
  for (size_t tr = 0; tr < train_list.size(); ++tr) {
    const auto last_time = static_cast<double>(m_last_timesteps.at(tr));
    exit_times.emplace_back(last_time);
    stop_times.emplace_back(instance.get_const_schedule(tr).get_stops().size(),
                            last_time);
  }
  m_objective_upper_bound = instance.get_objective_val(exit_times, stop_times);
}

size_t
cda_rail::solver::simulation_based::SimulationInstance::get_entry_timestep(
    size_t tr) const {
  return static_cast<size_t>(
      get_instance().get_const_schedule(tr).get_entry_time());
}
