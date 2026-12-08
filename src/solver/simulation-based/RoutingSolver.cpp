#include "solver/simulation-based/RoutingSolver.hpp"

#include "CustomExceptions.hpp"
#include "solver/simulation-based/RoutingSolution.hpp"
#include "solver/simulation-based/SolverResult.hpp"
#include "solver/simulation-based/TrainTrajectory.hpp"

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <functional>
#include <iterator>
#include <openGA.hpp>
#include <optional>
#include <plog/Log.h>
#include <random>
#include <ranges>
#include <utility>
#include <vector>

namespace {
using Clock = std::chrono::steady_clock;

bool deadline_passed(
    const cda_rail::solver::simulation_based::SearchLimits& limits) {
  return limits.deadline.has_value() && Clock::now() >= limits.deadline.value();
}

// The cost that openGA stores for every chromosome
struct MiddleCost {
  double score;
};
using GaType =
    EA::Genetic<cda_rail::solver::simulation_based::RoutingSolutionSet,
                MiddleCost>;
} // namespace

std::function<double()>
cda_rail::solver::simulation_based::RoutingSolver::rnd01() {
  return [this] {
    return std::uniform_real_distribution<double>(0.0, 1.0)(m_rng_engine);
  };
}

cda_rail::solver::simulation_based::SolverResult
cda_rail::solver::simulation_based::RoutingSolver::evaluate(
    RoutingSolutionSet solutions) {
  ++m_evaluations;
  return {m_instance.get(), std::move(solutions)};
}

cda_rail::solver::simulation_based::SolverResult
cda_rail::solver::simulation_based::RoutingSolver::repeat(
    const SearchLimits&                  limits,
    const std::function<SolverResult()>& round) const {
  if (!limits.deadline.has_value() && !limits.max_stall_time.has_value()) {
    throw exceptions::InvalidInputException(
        "The search needs a time limit or a maximal stall time.");
  }
  std::optional<SolverResult> best;
  auto                        last_improvement = Clock::now();
  bool                        stop             = false;
  while (!stop) {
    auto result = round();
    if (!best.has_value() || result.get_score_set().get_score() <
                                 best->get_score_set().get_score()) {
      best             = std::move(result);
      last_improvement = Clock::now();
      // NOLINTBEGIN(cppcoreguidelines-pro-type-reinterpret-cast,readability-inconsistent-ifelse-braces)
      PLOGD << "New best score " << best->get_score_set().get_score()
            << " with objective " << best->get_score_set().objective
            << " and penalty " << best->get_score_set().get_penalty()
            << " after " << get_evaluations() << " evaluations";
      // NOLINTEND(cppcoreguidelines-pro-type-reinterpret-cast,readability-inconsistent-ifelse-braces)
    }
    stop = deadline_passed(limits) ||
           (limits.max_stall_time.has_value() &&
            Clock::now() - last_improvement >= limits.max_stall_time.value());
  }
  // The loop runs at least once
  // NOLINTBEGIN(bugprone-unchecked-optional-access)
  return std::move(best.value());
  // NOLINTEND(bugprone-unchecked-optional-access)
}

cda_rail::solver::simulation_based::SolverResult
cda_rail::solver::simulation_based::RoutingSolver::random_search(
    const SearchLimits& limits) {
  const auto rnd = rnd01();
  return repeat(limits, [&] {
    return evaluate(random_routing_solution_set(m_instance.get(), rnd));
  });
}

cda_rail::solver::simulation_based::SolverResult
cda_rail::solver::simulation_based::RoutingSolver::local_search(
    RoutingSolutionSet starting_solution, const LocalParams& params,
    const SearchLimits& limits, const std::function<double()>& rnd01) {
  auto   current  = evaluate(std::move(starting_solution));
  double fraction = params.start_sampling_range_fraction;
  while (fraction > params.abort_sampling_range_fraction &&
         !deadline_passed(limits)) {
    auto solutions = current.get_solutions();
    solutions.perturb(m_instance.get(), fraction, rnd01);
    auto candidate = evaluate(std::move(solutions));
    if (candidate.get_score_set().get_score() <
        current.get_score_set().get_score()) {
      current = std::move(candidate);
    } else {
      fraction *= params.contraction_coeff;
    }
  }
  return current;
}

cda_rail::solver::simulation_based::SolverResult
cda_rail::solver::simulation_based::RoutingSolver::random_local_search(
    const LocalParams& params, const SearchLimits& limits) {
  const auto rnd = rnd01();
  return repeat(limits, [&] {
    return local_search(random_routing_solution_set(m_instance.get(), rnd),
                        params, limits, rnd);
  });
}

cda_rail::solver::simulation_based::SolverResult
cda_rail::solver::simulation_based::RoutingSolver::greedy_solution(
    const GreedyParams& params, const SearchLimits& limits) {
  const auto& instance = m_instance.get();
  const auto  rnd      = rnd01();

  std::vector<size_t> order;
  std::ranges::copy(
      std::views::iota(size_t{0},
                       instance.get_instance().get_const_train_list().size()),
      std::back_inserter(order));
  std::ranges::shuffle(order, m_rng_engine);

  SolverResult result(instance);
  for (const auto tr : order) {
    std::optional<SolverResult> best;
    auto                        last_improvement = Clock::now();
    while (!best.has_value() ||
           (Clock::now() - last_improvement < params.per_train_stall_time &&
            !deadline_passed(limits))) {
      auto            candidate = result;
      auto            solution  = random_routing_solution(instance, tr, rnd);
      TrainTrajectory trajectory(instance, tr, solution);
      candidate.insert_or_assign(instance, tr, std::move(solution),
                                 std::move(trajectory));
      ++m_evaluations;
      if (!best.has_value() || candidate.get_score_set().get_score() <
                                   best->get_score_set().get_score()) {
        best             = std::move(candidate);
        last_improvement = Clock::now();
      }
    }
    result = std::move(best.value());
  }
  return result;
}

cda_rail::solver::simulation_based::SolverResult
cda_rail::solver::simulation_based::RoutingSolver::greedy_search(
    const GreedyParams& params, const SearchLimits& limits) {
  return repeat(limits, [&] { return greedy_solution(params, limits); });
}

cda_rail::solver::simulation_based::SolverResult
cda_rail::solver::simulation_based::RoutingSolver::grasp_search(
    const GreedyParams& greedy_params, const LocalParams& local_params,
    const SearchLimits& limits) {
  return repeat(limits, [&] {
    return local_search(greedy_solution(greedy_params, limits).get_solutions(),
                        local_params, limits);
  });
}

cda_rail::solver::simulation_based::SolverResult
cda_rail::solver::simulation_based::RoutingSolver::genetic_search(
    const GeneticParams& params, bool local_improv,
    const SearchLimits& limits) {
  // The local search that improves every crossover, as chosen by Severin
  static constexpr LocalParams CROSSOVER_LOCAL_PARAMS{
      .start_sampling_range_fraction = 0.05,
      .abort_sampling_range_fraction = 0.01,
      .contraction_coeff             = 0.9,
  };

  GaType ga_obj;
  ga_obj.problem_mode       = EA::GA_MODE::SOGA;
  ga_obj.multi_threading    = params.is_multithread;
  ga_obj.idle_delay_us      = 0; // switch between threads quickly
  ga_obj.verbose            = false;
  ga_obj.population         = params.population;
  ga_obj.generation_max     = params.gen_max;
  ga_obj.best_stall_max     = params.stall_max;
  ga_obj.elite_count        = params.n_elite;
  ga_obj.crossover_fraction = params.xover_frac;
  ga_obj.mutation_rate      = params.mut_rate;

  ga_obj.calculate_SO_total_fitness =
      [](const GaType::thisChromosomeType& chromosome) {
        return chromosome.middle_costs.score;
      };
  ga_obj.init_genes = [this](RoutingSolutionSet&            genes,
                             const std::function<double()>& rnd) {
    genes = random_routing_solution_set(m_instance.get(), rnd);
  };
  ga_obj.eval_solution = [this](const RoutingSolutionSet& genes,
                                MiddleCost&               cost) {
    cost.score = evaluate(genes).get_score_set().get_score();
    return true;
  };
  ga_obj.mutate = [this](const RoutingSolutionSet&      genes,
                         const std::function<double()>& rnd,
                         double                         shrink_scale) {
    auto mutated = genes;
    mutated.perturb(m_instance.get(), shrink_scale, rnd);
    return mutated;
  };
  ga_obj.crossover = [this, local_improv,
                      &limits](const RoutingSolutionSet&      genes_1,
                               const RoutingSolutionSet&      genes_2,
                               const std::function<double()>& rnd) {
    RoutingSolutionSet child;
    for (size_t tr = 0; tr < genes_1.solutions.size(); ++tr) {
      child.solutions.emplace_back(rnd() > 0.5 ? genes_1.solutions.at(tr)
                                               : genes_2.solutions.at(tr));
    }
    if (local_improv) {
      return local_search(std::move(child), CROSSOVER_LOCAL_PARAMS, limits, rnd)
          .get_solutions();
    }
    return child;
  };
  ga_obj.SO_report_generation =
      [&ga_obj, &limits](int                               generation,
                         const GaType::thisGenerationType& last_generation,
                         const RoutingSolutionSet& /*best_genes*/) {
        // NOLINTBEGIN(cppcoreguidelines-pro-type-reinterpret-cast,readability-inconsistent-ifelse-braces)
        PLOGD << "Generation " << generation << ": best score "
              << last_generation.best_total_cost << ", average score "
              << last_generation.average_cost;
        // NOLINTEND(cppcoreguidelines-pro-type-reinterpret-cast,readability-inconsistent-ifelse-braces)
        if (deadline_passed(limits)) {
          ga_obj.user_request_stop = true;
        }
      };
  ga_obj.solve();

  return evaluate(ga_obj.last_generation.chromosomes
                      .at(ga_obj.last_generation.best_chromosome_index)
                      .genes);
}
