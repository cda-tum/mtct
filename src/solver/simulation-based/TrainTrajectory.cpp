#include "solver/simulation-based/TrainTrajectory.hpp"

#include "CustomExceptions.hpp"
#include "Definitions.hpp"
#include "probleminstances/GeneralPerformanceOptimizationInstance.hpp"
#include "solver/simulation-based/RoutingSolution.hpp"
#include "solver/simulation-based/SimulationInstance.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <iterator>
#include <optional>
#include <vector>

namespace {
// Tolerance for positions and speeds of the simulation
constexpr double EPS = 1e-6;
// Tolerance up to which the braking that the previous time step checked still
// holds once it is evaluated from the new position
constexpr double BRAKING_SLACK = 10 * EPS;
// Number of bisection steps to find the highest feasible speed
constexpr int BISECTION_STEPS = 50;

// A part of the route together with its speed limit
struct RouteSection {
  double start;
  double end;
  double max_speed;
};

// A position that the front of the train must not pass faster than max_speed
struct SpeedRestriction {
  double pos;
  double max_speed;
};

// Position and speed of the front at the end of a time step
struct StepEnd {
  double pos;
  double speed;
};

// Position and speed of the front at time t
struct Sample {
  double t;
  double pos;
  double speed;
};
} // namespace

cda_rail::solver::simulation_based::TrainTrajectory::TrainTrajectory(
    const SimulationInstance& instance, size_t tr,
    const RoutingSolution& solution)
    : m_train(tr), m_first_timestep(instance.get_entry_timestep(tr)) {
  build_route(instance, solution.switch_directions);
  plan_stops(instance);
  simulate(instance, solution.v_targets);
}

void cda_rail::solver::simulation_based::TrainTrajectory::build_route(
    const SimulationInstance&  instance,
    const std::vector<double>& switch_directions) {
  const auto& network     = instance.get_instance().get_const_network();
  const auto& schedule    = instance.get_instance().get_const_schedule(m_train);
  const auto& usable      = instance.get_usable_edges(m_train);
  const auto  exit_vertex = schedule.get_exit_vertex();

  index_set  used_edges;
  size_t     n_choices = 0;
  const auto choose    = [&](const index_set& edges) -> std::optional<size_t> {
    index_vector candidates;
    std::ranges::copy_if(edges, std::back_inserter(candidates), [&](size_t e) {
      return usable.contains(e) && !used_edges.contains(e);
    });
    if (candidates.empty()) {
      return std::nullopt;
    }
    std::ranges::sort(candidates);
    if (candidates.size() == 1) {
      return candidates.front();
    }
    const auto direction = n_choices < switch_directions.size()
                               ? switch_directions.at(n_choices)
                               : 0.0;
    ++n_choices;
    return candidates.at(static_cast<size_t>(
        std::round(direction * static_cast<double>(candidates.size() - 1))));
  };

  auto next_edge = choose(network.out_edges(schedule.get_entry_vertex()));
  if (!next_edge.has_value()) {
    throw exceptions::ConsistencyException("Train " +
                                           instance.get_instance()
                                               .get_const_train_list()
                                               .get_train(m_train)
                                               .get_name() +
                                           " cannot enter the network.");
  }
  while (next_edge.has_value()) {
    m_edges.emplace_back(next_edge.value());
    used_edges.insert(next_edge.value());
    next_edge = network.get_edge(next_edge.value()).target == exit_vertex
                    ? std::nullopt
                    : choose(network.get_successors(next_edge.value()));
  }
  m_reaches_exit = network.get_edge(m_edges.back()).target == exit_vertex;

  m_edge_starts.reserve(m_edges.size() + 1);
  m_edge_starts.emplace_back(0.0);
  for (const auto e : m_edges) {
    m_edge_starts.emplace_back(m_edge_starts.back() +
                               network.get_edge(e).length);
  }
}

void cda_rail::solver::simulation_based::TrainTrajectory::plan_stops(
    const SimulationInstance& instance) {
  const auto& gpoi = instance.get_instance();
  const auto  length =
      gpoi.get_const_train_list().get_train(m_train).get_length();

  double previous_stop = 0.0;
  for (const auto& stop : gpoi.get_const_schedule(m_train).get_stops()) {
    const auto&           tracks = stop.get_station().tracks;
    std::optional<double> stop_pos;
    std::optional<double> platform_start;
    for (size_t i = 0; i < m_edges.size() && !stop_pos.has_value(); ++i) {
      if (!tracks.contains(m_edges.at(i))) {
        platform_start.reset();
      } else {
        if (!platform_start.has_value()) {
          platform_start = m_edge_starts.at(i);
        }
        const auto platform_end = m_edge_starts.at(i + 1);
        const bool platform_ends =
            i + 1 == m_edges.size() || !tracks.contains(m_edges.at(i + 1));
        if (platform_ends &&
            platform_end - platform_start.value() >= length - EPS &&
            platform_end > previous_stop + EPS) {
          stop_pos = platform_end;
        }
      }
    }
    m_stop_positions.emplace_back(stop_pos);
    if (stop_pos.has_value()) {
      previous_stop = stop_pos.value();
    }
  }
  m_arrival_times.assign(m_stop_positions.size(), std::nullopt);
}

void cda_rail::solver::simulation_based::TrainTrajectory::simulate(
    const SimulationInstance& instance, const SpeedTargets& v_targets) {
  const auto& gpoi         = instance.get_instance();
  const auto& network      = gpoi.get_const_network();
  const auto& train        = gpoi.get_const_train_list().get_train(m_train);
  const auto& schedule     = gpoi.get_const_schedule(m_train);
  const auto& stops        = schedule.get_stops();
  const auto  a            = train.get_acceleration();
  const auto  d            = train.get_deceleration();
  const auto  length       = train.get_length();
  const auto  route_length = get_route_length();
  const auto  end_pos   = m_reaches_exit ? route_length + length : route_length;
  const auto  end_speed = m_reaches_exit ? schedule.get_exit_velocity() : 0.0;

  std::vector<RouteSection> sections;
  sections.reserve(m_edges.size() + 1);
  for (size_t i = 0; i < m_edges.size(); ++i) {
    sections.push_back({
        .start     = m_edge_starts.at(i),
        .end       = m_edge_starts.at(i + 1),
        .max_speed = network.get_edge(m_edges.at(i)).max_speed,
    });
  }
  sections.push_back({
      .start     = route_length,
      .end       = INF,
      .max_speed = m_reaches_exit ? sections.back().max_speed : 0.0,
  });

  const auto next_served_stop = [this](size_t from) {
    while (from < m_stop_positions.size() &&
           !m_stop_positions.at(from).has_value()) {
      ++from;
    }
    return from;
  };

  size_t timestep      = m_first_timestep;
  double pos           = 0.0;
  double v             = schedule.get_initial_velocity();
  size_t first_section = 0; // the first section that the rear has not left
  size_t next_stop     = next_served_stop(0);
  double hold_until    = 0.0;
  bool   left          = false;
  // Whether the train cannot brake for a restriction, after which it is not
  // simulated any further, so that it does not leave the network
  bool infeasible = false;
  m_positions.emplace_back(pos);
  m_speeds.emplace_back(v);

  while (!left && !infeasible &&
         timestep < instance.get_last_timestep(m_train)) {
    StepEnd step_end{.pos = pos, .speed = 0.0};
    bool    stops_within_step = false;
    if (static_cast<double>(timestep) + EPS >= hold_until) {
      while (sections.at(first_section).end <= pos - length + EPS) {
        ++first_section;
      }
      // Exactly at the speed limits rather than up to the bisection tolerance
      auto speed_cap = train.get_max_speed();
      for (size_t i = first_section;
           i < sections.size() && sections.at(i).start < pos + EPS; ++i) {
        speed_cap = std::min(speed_cap, sections.at(i).max_speed);
      }
      const auto w_lo = std::max(v - d, 0.0);
      const auto w_des =
          std::clamp(std::min(v_targets.find_target_speed(timestep), speed_cap),
                     w_lo, v + a);

      const auto reach =
          pos + ((v + w_des) / 2) + (w_des * w_des / (2 * d)) + EPS;
      std::vector<SpeedRestriction> restrictions;
      for (size_t i = first_section;
           i < sections.size() && sections.at(i).start <= reach; ++i) {
        if (sections.at(i).start > pos + EPS) {
          restrictions.push_back({
              .pos       = sections.at(i).start,
              .max_speed = sections.at(i).max_speed,
          });
        }
      }
      if (next_stop < m_stop_positions.size()) {
        restrictions.push_back(
            {.pos = m_stop_positions.at(next_stop).value(), .max_speed = 0.0});
      }
      if (m_reaches_exit) {
        restrictions.push_back({.pos = end_pos, .max_speed = end_speed});
      }

      // Whether the train can have speed w at the end of this time step, where
      // the braking for the restrictions holds up to tol
      const auto feasible = [&](double w, double tol) {
        const auto new_pos = pos + ((v + w) / 2);
        for (size_t i = first_section;
             i < sections.size() && sections.at(i).start < new_pos - EPS; ++i) {
          if (w > sections.at(i).max_speed + EPS) {
            return false;
          }
        }
        return std::ranges::all_of(
            restrictions, [&](const SpeedRestriction& restriction) {
              const auto s     = restriction.pos;
              const auto max_v = restriction.max_speed;
              if (new_pos <= s + tol) {
                return w <= max_v ||
                       new_pos + (((w * w) - (max_v * max_v)) / (2 * d)) <=
                           s + tol;
              }
              // s is passed within this time step
              if (w > max_v + EPS) {
                return false;
              }
              return v <= max_v ||
                     (v - w > EPS &&
                      pos + (((v * v) - (max_v * max_v)) / (2 * (v - w))) <=
                          s + tol);
            });
      };

      double w = w_des;
      if (!feasible(w_des, EPS)) {
        if (feasible(w_lo, EPS)) {
          double lo = w_lo;
          double hi = w_des;
          for (int i = 0; i < BISECTION_STEPS; ++i) {
            const auto mid = (lo + hi) / 2;
            if (feasible(mid, EPS)) {
              lo = mid;
            } else {
              hi = mid;
            }
          }
          w = lo;
        } else {
          // The train comes to a standstill within this time step
          std::optional<double> stop_point;
          for (const auto& restriction : restrictions) {
            if (restriction.max_speed <= EPS &&
                (!stop_point.has_value() ||
                 restriction.pos < stop_point.value())) {
              stop_point = restriction.pos;
            }
          }
          // Whether braking uniformly from v to a standstill at stop keeps the
          // speed restrictions before stop
          const auto keeps_restrictions = [&](double stop) {
            return std::ranges::all_of(
                restrictions, [&](const SpeedRestriction& restriction) {
                  const auto s     = restriction.pos;
                  const auto max_v = restriction.max_speed + EPS;
                  return s >= stop - EPS ||
                         v * v * (1 - ((s - pos) / (stop - pos))) <=
                             max_v * max_v;
                });
          };
          const bool stop_within_reach =
              stop_point.has_value() &&
              stop_point.value() - pos <= (v / 2) + EPS;
          if (stop_within_reach &&
              stop_point.value() - pos < (v * v / (2 * d)) - BRAKING_SLACK) {
            // The deceleration does not suffice to stop there
            infeasible = true;
          } else if (stop_within_reach &&
                     keeps_restrictions(stop_point.value())) {
            step_end          = {.pos = stop_point.value(), .speed = 0.0};
            stops_within_step = true;
          } else if (v <= d) {
            // With the maximal deceleration, possibly before stop_point. No
            // braking keeps a restriction that this one violates.
            step_end          = {.pos = pos + (v * v / (2 * d)), .speed = 0.0};
            stops_within_step = true;
            infeasible        = std::ranges::any_of(
                restrictions, [&](const SpeedRestriction& restriction) {
                  const auto s     = restriction.pos;
                  const auto max_v = restriction.max_speed;
                  return pos + (((v * v) - (max_v * max_v)) / (2 * d)) >
                         s + BRAKING_SLACK;
                });
          } else {
            // Braking as hard as possible is infeasible unless the braking
            // checked by the previous time step holds up to the slack
            w          = w_lo;
            infeasible = !feasible(w_lo, BRAKING_SLACK);
          }
        }
      }
      if (!stops_within_step) {
        step_end = {.pos = pos + ((v + w) / 2), .speed = w};
      }
    }
    if (infeasible) {
      continue;
    }

    // Braking uniformly from v to 0 takes this fraction of the time step
    const auto standstill_tau =
        stops_within_step && v > EPS
            ? std::min(2 * (step_end.pos - pos) / v, 1.0)
            : 1.0;

    if (m_reaches_exit && step_end.pos >= end_pos - EPS) {
      auto tau = standstill_tau;
      if (!stops_within_step && step_end.pos > end_pos + EPS) {
        const auto dv  = step_end.speed - v;
        const auto gap = end_pos - pos;
        tau            = std::abs(dv) < EPS
                             ? gap / v
                             : (std::sqrt((v * v) + (2 * dv * gap)) - v) / dv;
      }
      m_rear_exit_time = static_cast<double>(timestep) + tau;
      m_rear_exit_speed =
          stops_within_step ? step_end.speed : v + ((step_end.speed - v) * tau);
      left = true;
    } else {
      const auto step_start = static_cast<double>(timestep);
      ++timestep;
      pos = step_end.pos;
      v   = step_end.speed;
      m_positions.emplace_back(pos);
      m_speeds.emplace_back(v);

      if (next_stop < m_stop_positions.size() &&
          pos >= m_stop_positions.at(next_stop).value() - EPS) {
        // Creeping within the bisection tolerance counts as standing still
        pos                           = m_stop_positions.at(next_stop).value();
        v                             = 0.0;
        m_positions.back()            = pos;
        m_speeds.back()               = v;
        const auto& stop              = stops.at(next_stop);
        const auto  arrival           = step_start + standstill_tau;
        m_arrival_times.at(next_stop) = arrival;
        hold_until = std::max(arrival + stop.get_service_duration(),
                              stop.get_earliest_departure());
        next_stop  = next_served_stop(next_stop + 1);
      }
    }
  }
}

std::optional<double>
cda_rail::solver::simulation_based::TrainTrajectory::get_exit_time(
    const SimulationInstance& instance) const {
  if (!m_rear_exit_time.has_value()) {
    return std::nullopt;
  }
  return std::max(
      m_rear_exit_time.value(),
      instance.get_instance().get_const_schedule(m_train).get_exit_time());
}

size_t
cda_rail::solver::simulation_based::TrainTrajectory::missed_stops() const {
  return static_cast<size_t>(std::ranges::count_if(
      m_arrival_times, [](const auto& t) { return !t.has_value(); }));
}

double
cda_rail::solver::simulation_based::TrainTrajectory::remaining_route_fraction(
    const SimulationInstance& instance) const {
  if (m_rear_exit_time.has_value()) {
    return 0.0;
  }
  if (!m_reaches_exit) {
    return 1.0;
  }
  const auto end_pos = get_route_length() + instance.get_instance()
                                                .get_const_train_list()
                                                .get_train(m_train)
                                                .get_length();
  return (end_pos - m_positions.back()) / end_pos;
}

void cda_rail::solver::simulation_based::TrainTrajectory::add_to_solution(
    const SimulationInstance&                             instance,
    instances::SolGeneralPerformanceOptimizationInstance& solution) const {
  const auto& train =
      instance.get_instance().get_const_train_list().get_train(m_train);
  const auto& tr_name = train.get_name();

  solution.add_empty_route(tr_name);
  for (const auto e : m_edges) {
    solution.push_back_edge_to_route(tr_name, e);
  }

  std::vector<Sample> samples;
  samples.reserve(m_positions.size() + m_arrival_times.size() + 1);
  for (size_t i = 0; i < m_positions.size(); ++i) {
    samples.push_back({
        .t     = static_cast<double>(m_first_timestep + i),
        .pos   = m_positions.at(i),
        .speed = m_speeds.at(i),
    });
  }
  for (size_t stop = 0; stop < m_arrival_times.size(); ++stop) {
    const auto& arrival  = m_arrival_times.at(stop);
    const auto& stop_pos = m_stop_positions.at(stop);
    if (arrival.has_value() && stop_pos.has_value()) {
      samples.push_back({
          .t     = arrival.value(),
          .pos   = stop_pos.value(),
          .speed = 0.0,
      });
    }
  }
  std::ranges::sort(samples, {}, &Sample::t);
  const auto [last, end] = std::ranges::unique(samples, {}, &Sample::t);
  samples.erase(last, end);
  if (m_rear_exit_time.has_value()) {
    samples.push_back({
        .t     = m_rear_exit_time.value(),
        .pos   = get_route_length() + train.get_length(),
        .speed = m_rear_exit_speed,
    });
  }

  for (size_t i = 0; i < samples.size(); ++i) {
    const bool constant_speed =
        i > 0 && i + 1 < samples.size() &&
        samples.at(i - 1).speed == samples.at(i).speed &&
        samples.at(i).speed == samples.at(i + 1).speed;
    if (!constant_speed) {
      solution.add_train_pos(tr_name, samples.at(i).t, samples.at(i).pos);
      solution.add_train_speed(tr_name, samples.at(i).t, samples.at(i).speed);
    }
  }
}
