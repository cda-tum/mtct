#ifndef CDA_RAIL_SOLVER_SIMULATION_BASED_ROUTINGSOLVER_HPP
#define CDA_RAIL_SOLVER_SIMULATION_BASED_ROUTINGSOLVER_HPP

#include "solver/simulation-based/RoutingSolution.hpp"
#include "solver/simulation-based/SimulationInstance.hpp"
#include "solver/simulation-based/SolverResult.hpp"

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <optional>
#include <random>
#include <utility>

namespace cda_rail::solver::simulation_based {
/**
 * @brief Parameters of the Luus-Jaakola local search, see
 *        RoutingSolver::local_search.
 */
struct LocalParams {
  double start_sampling_range_fraction{0.4};
  double abort_sampling_range_fraction{0.001};
  double contraction_coeff{0.99};
};

/**
 * @brief Parameters of the greedy construction, see
 *        RoutingSolver::greedy_solution.
 */
struct GreedyParams {
  std::chrono::milliseconds per_train_stall_time{10};
};

/**
 * @brief Parameters of the genetic algorithm, see
 *        RoutingSolver::genetic_search, as used by openGA.
 */
struct GeneticParams {
  bool         is_multithread{false};
  unsigned int population{1000};
  int          gen_max{100};
  int          stall_max{10};
  int          n_elite{10};
  double       xover_frac{0.7};
  double       mut_rate{0.1};
};

/**
 * @brief When a search stops, i.e., at the deadline or once the best result
 *        has not improved for the maximal stall time.
 */
struct SearchLimits {
  std::optional<std::chrono::steady_clock::time_point> deadline;
  std::optional<std::chrono::milliseconds>             max_stall_time;
};

/**
 * @brief Searches routing solutions by simulating them, see SolverResult for
 *        how they are compared.
 *
 * Except for the genetic algorithm, the searches repeat their rounds until one
 * of the search limits is reached, and keep the best result.
 */
class RoutingSolver {
  std::reference_wrapper<const SimulationInstance> m_instance;
  std::ranlux24_base                               m_rng_engine;
  std::atomic<size_t>                              m_evaluations{0};

  /** @brief Uniform random numbers in [0, 1] from the engine of the solver. */
  [[nodiscard]] std::function<double()> rnd01();
  /** @brief Simulates and evaluates @p solutions. */
  [[nodiscard]] SolverResult evaluate(RoutingSolutionSet solutions);
  /**
   * @brief Repeats a round of a search at least once until the limits are
   *        reached.
   *
   * @param limits When to stop.
   * @param round One round of the search.
   * @return The best result of all rounds.
   * @throws cda_rail::exceptions::InvalidInputException If @p limits contain
   *         neither a deadline nor a maximal stall time.
   */
  [[nodiscard]] SolverResult
  repeat(const SearchLimits&                  limits,
         const std::function<SolverResult()>& round) const;

public:
  /**
   * @brief Constructs the solver for an instance.
   *
   * @param instance The instance of the search, which has to outlive the
   *        solver.
   * @param seed The seed of the random engine.
   */
  RoutingSolver(const SimulationInstance& instance, uint32_t seed)
      : m_instance(instance), m_rng_engine(seed) {}

  /** @brief How many routing solution sets have been evaluated so far. */
  [[nodiscard]] size_t get_evaluations() const { return m_evaluations; }

  /**
   * @brief Evaluates random routing solution sets.
   *
   * @param limits When to stop.
   * @return The best result found.
   */
  [[nodiscard]] SolverResult random_search(const SearchLimits& limits);

  /**
   * @brief Improves @p starting_solution by a Luus-Jaakola local search.
   *
   * The solution is perturbed with the current sampling range, see
   * RoutingSolutionSet::perturb. If this improves the score, it is kept.
   * Otherwise, the sampling range is contracted, until it is below the abort
   * fraction or the deadline of @p limits is reached.
   *
   * @param starting_solution The solution to start from.
   * @param params The parameters of the search.
   * @param limits Only the deadline is used.
   * @param rnd01 Uniform random numbers in [0, 1].
   * @return The best result found.
   * @throws cda_rail::exceptions::InvalidInputException If the abort fraction
   *         is not positive or the contraction coefficient is not in [0, 1),
   *         with which the search might not terminate.
   */
  [[nodiscard]] SolverResult local_search(RoutingSolutionSet  starting_solution,
                                          const LocalParams&  params,
                                          const SearchLimits& limits,
                                          const std::function<double()>& rnd01);
  /** @brief Same as above, using the random engine of the solver. */
  [[nodiscard]] SolverResult local_search(RoutingSolutionSet  starting_solution,
                                          const LocalParams&  params,
                                          const SearchLimits& limits) {
    return local_search(std::move(starting_solution), params, limits, rnd01());
  }

  /**
   * @brief Improves random routing solution sets by local search.
   *
   * @param params The parameters of the local search.
   * @param limits When to stop.
   * @return The best result found.
   */
  [[nodiscard]] SolverResult random_local_search(const LocalParams&  params,
                                                 const SearchLimits& limits);

  /**
   * @brief Constructs a solution greedily, adding the trains in random order.
   *
   * For every train, random routing solutions are evaluated together with the
   * trains added before, until the best one has not improved for the
   * per-train stall time. The best one is kept.
   *
   * @param params The parameters of the construction.
   * @param limits Only the deadline is used, after which every remaining train
   *        gets the first solution that is evaluated for it.
   * @return The constructed result, which contains every train.
   */
  [[nodiscard]] SolverResult greedy_solution(const GreedyParams& params,
                                             const SearchLimits& limits);

  /**
   * @brief Repeats the greedy construction.
   *
   * @param params The parameters of the construction.
   * @param limits When to stop.
   * @return The best result found.
   */
  [[nodiscard]] SolverResult greedy_search(const GreedyParams& params,
                                           const SearchLimits& limits);

  /**
   * @brief Repeats the greedy construction, followed by a local search, i.e.,
   *        a greedy randomized adaptive search procedure.
   *
   * @param greedy_params The parameters of the construction.
   * @param local_params The parameters of the local search.
   * @param limits When to stop.
   * @return The best result found.
   */
  [[nodiscard]] SolverResult grasp_search(const GreedyParams& greedy_params,
                                          const LocalParams&  local_params,
                                          const SearchLimits& limits);

  /**
   * @brief Searches by the genetic algorithm of openGA.
   *
   * A mutation perturbs a solution set, see RoutingSolutionSet::perturb, and a
   * crossover takes the routing solution of every train from either parent.
   * The search stops after the maximal number of generations, once the best
   * solution has not improved for the maximal number of stall generations, or
   * at the deadline of @p limits.
   *
   * The random engine of openGA is seeded by the engine of the solver, so the
   * search is reproducible unless it runs multithreaded or stops at the
   * deadline.
   *
   * @param params The parameters of the genetic algorithm.
   * @param local_improv Whether every crossover is improved by a short local
   *        search.
   * @param limits Only the deadline is used.
   * @return The best result of the last generation.
   * @throws cda_rail::exceptions::InvalidInputException If openGA cannot
   *         handle @p params, e.g., more elites than the population, a
   *         crossover fraction that is not in (0, 1], or crossovers within a
   *         population of one.
   */
  [[nodiscard]] SolverResult genetic_search(const GeneticParams& params,
                                            bool                 local_improv,
                                            const SearchLimits&  limits);
};
} // namespace cda_rail::solver::simulation_based

#endif // CDA_RAIL_SOLVER_SIMULATION_BASED_ROUTINGSOLVER_HPP
