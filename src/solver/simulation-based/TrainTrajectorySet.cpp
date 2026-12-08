#include "solver/simulation-based/TrainTrajectorySet.hpp"

#include "Definitions.hpp"
#include "EOMHelper.hpp"
#include "solver/simulation-based/RoutingSolution.hpp"
#include "solver/simulation-based/SimulationInstance.hpp"
#include "solver/simulation-based/TrainTrajectory.hpp"

#include <algorithm>
#include <cstddef>
#include <iterator>
#include <optional>
#include <utility>
#include <vector>

namespace {
// Tolerance for positions and times
constexpr double EPS = 1e-6;

// The part of a track, in the direction of its edge with the smaller index,
// that a train reserves
struct TrackReservation {
  size_t track;
  double from;
  double to;
  size_t train;
};

// A vertex that a train blocks for the other trains within a time interval
struct VertexBlock {
  size_t vertex;
  double from;
  double to;
  size_t train;
};

// The part of its route that a train reserves at a time step, and whether it
// reserves beyond the vertex at which it leaves the network
struct RouteReservation {
  double from;
  double to;
  bool   beyond_exit;
};

RouteReservation route_reservation(
    const cda_rail::solver::simulation_based::SimulationInstance& instance,
    const cda_rail::solver::simulation_based::TrainTrajectory&    trajectory,
    size_t                                                        timestep) {
  const auto& train = instance.get_instance().get_const_train_list().get_train(
      trajectory.get_train());
  const auto braking_point = [&](size_t t) {
    return trajectory.get_position(t) +
           cda_rail::braking_distance(trajectory.get_speed(t),
                                      train.get_deceleration());
  };
  auto to = braking_point(timestep);
  if (timestep < trajectory.get_last_timestep()) {
    to = std::max(to, braking_point(timestep + 1));
  } else if (trajectory.get_rear_exit_time().has_value()) {
    // The train leaves the network until the next time step
    to = cda_rail::INF;
  }
  const auto route_length = trajectory.get_route_length();
  return {
      .from =
          std::max(trajectory.get_position(timestep) - train.get_length(), 0.0),
      .to          = std::min(to, route_length),
      .beyond_exit = trajectory.reaches_exit() && to > route_length + EPS,
  };
}
} // namespace

cda_rail::solver::simulation_based::TrainTrajectorySet::TrainTrajectorySet(
    const SimulationInstance& instance,
    const RoutingSolutionSet& solution_set) {
  m_trajectories.reserve(solution_set.solutions.size());
  for (size_t tr = 0; tr < solution_set.solutions.size(); ++tr) {
    m_trajectories.emplace_back(
        TrainTrajectory(instance, tr, solution_set.solutions.at(tr)));
  }
}

void cda_rail::solver::simulation_based::TrainTrajectorySet::insert_or_assign(
    TrainTrajectory trajectory) {
  const auto tr         = trajectory.get_train();
  m_trajectories.at(tr) = std::move(trajectory);
}

// Computes the total collision penalty for a set of simulated train
// trajectories. The penalty is based on overlapping resource usage
// (vertices/tracks) over time.
size_t cda_rail::solver::simulation_based::collision_penalty(
    const SimulationInstance& instance,
    const TrainTrajectorySet& trajectories) {
  const auto& gpoi    = instance.get_instance();
  const auto& network = gpoi.get_const_network();

  // Phase 1: Build vertex blocking intervals induced by each train trajectory.
  // These blocks model headway occupancy at entry/exit vertices.
  std::vector<VertexBlock> vertex_blocks;
  std::optional<size_t>    first_timestep;
  size_t                   last_timestep = 0;
  for (size_t tr = 0; tr < trajectories.size(); ++tr) {
    const auto& trajectory = trajectories.get_trajectory(tr);
    if (trajectory.has_value()) {
      const auto& schedule = gpoi.get_const_schedule(tr);
      const auto  entry_time =
          static_cast<double>(trajectory->get_first_timestep());
      // Entry vertex is blocked from train appearance until headway expires.
      vertex_blocks.push_back({
          .vertex = schedule.get_entry_vertex(),
          .from   = entry_time,
          .to     = entry_time +
                    network.get_vertex(schedule.get_entry_vertex()).headway,
          .train  = tr,
      });
      const auto rear_exit_time = trajectory->get_rear_exit_time();
      const auto exit_time      = trajectory->get_exit_time(instance);
      if (rear_exit_time.has_value() && exit_time.has_value()) {
        // Exit vertex is blocked from rear arrival at exit until headway
        // expires.
        vertex_blocks.push_back({
            .vertex = schedule.get_exit_vertex(),
            .from   = rear_exit_time.value(),
            .to     = exit_time.value() +
                      network.get_vertex(schedule.get_exit_vertex()).headway,
            .train  = tr,
        });
      }
      // Track global timestep bounds to limit conflict evaluation to active
      // horizon.
      first_timestep =
          std::min(first_timestep.value_or(trajectory->get_first_timestep()),
                   trajectory->get_first_timestep());
      last_timestep = std::max(last_timestep, trajectory->get_last_timestep());
    }
  }
  const auto blocking_trains = [&vertex_blocks](size_t vertex, double t,
                                                size_t tr) {
    return static_cast<size_t>(
        std::ranges::count_if(vertex_blocks, [&](const VertexBlock& block) {
          return block.vertex == vertex && block.train != tr &&
                 block.from <= t + EPS && t < block.to - EPS;
        }));
  };

  size_t conflicts = 0;
  for (size_t tr = 0; tr < trajectories.size(); ++tr) {
    const auto& trajectory = trajectories.get_trajectory(tr);
    if (trajectory.has_value()) {
      conflicts += blocking_trains(
          gpoi.get_const_schedule(tr).get_entry_vertex(),
          static_cast<double>(trajectory->get_first_timestep()), tr);
    }
  }

  std::vector<TrackReservation>          track_reservations;
  std::vector<std::pair<size_t, size_t>> section_reservations;
  for (size_t t = first_timestep.value_or(1); t <= last_timestep; ++t) {
    track_reservations.clear();
    section_reservations.clear();
    for (size_t tr = 0; tr < trajectories.size(); ++tr) {
      const auto& trajectory = trajectories.get_trajectory(tr);
      if (!trajectory.has_value() || t < trajectory->get_first_timestep() ||
          t > trajectory->get_last_timestep()) {
        continue;
      }
      const auto reservation = route_reservation(instance, *trajectory, t);
      if (reservation.beyond_exit) {
        conflicts +=
            blocking_trains(gpoi.get_const_schedule(tr).get_exit_vertex(),
                            static_cast<double>(t), tr);
      }
      const auto& edges  = trajectory->get_edges();
      const auto& starts = trajectory->get_edge_starts();
      auto        i      = static_cast<size_t>(std::max<std::ptrdiff_t>(
          std::distance(starts.begin(),
                        std::ranges::upper_bound(starts, reservation.from)) -
              1,
          0));
      for (; i < edges.size() && starts.at(i) < reservation.to - EPS; ++i) {
        const auto from =
            std::max(reservation.from, starts.at(i)) - starts.at(i);
        const auto to =
            std::min(reservation.to, starts.at(i + 1)) - starts.at(i);
        if (to - from > EPS) {
          const auto e      = edges.at(i);
          const auto track  = instance.get_track_of_edge(e);
          const auto length = network.get_edge(e).length;
          // Positions on the track, which might point in the other direction
          const bool same_direction = track == e;
          track_reservations.push_back({
              .track = track,
              .from  = same_direction ? from : length - to,
              .to    = same_direction ? to : length - from,
              .train = tr,
          });
          if (const auto section = instance.get_section_of_edge(e);
              section.has_value()) {
            section_reservations.emplace_back(section.value(), tr);
          }
        }
      }
    }

    std::ranges::sort(track_reservations, [](const auto& lhs, const auto& rhs) {
      return std::pair{lhs.track, lhs.from} < std::pair{rhs.track, rhs.from};
    });
    for (size_t i = 0; i < track_reservations.size(); ++i) {
      const auto& reservation = track_reservations.at(i);
      for (size_t j = i + 1;
           j < track_reservations.size() &&
           track_reservations.at(j).track == reservation.track &&
           track_reservations.at(j).from < reservation.to - EPS;
           ++j) {
        if (track_reservations.at(j).train != reservation.train) {
          ++conflicts;
        }
      }
    }

    std::ranges::sort(section_reservations);
    const auto [last, end] = std::ranges::unique(section_reservations);
    section_reservations.erase(last, end);
    for (size_t i = 0; i < section_reservations.size(); ++i) {
      for (size_t j = i + 1;
           j < section_reservations.size() &&
           section_reservations.at(j).first == section_reservations.at(i).first;
           ++j) {
        ++conflicts;
      }
    }
  }
  return conflicts;
}
