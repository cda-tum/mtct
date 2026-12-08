#ifndef CDA_RAIL_SOLVER_SIMULATION_BASED_GENPOMOVINGBLOCKSIMULATIONSOLVER_HPP
#define CDA_RAIL_SOLVER_SIMULATION_BASED_GENPOMOVINGBLOCKSIMULATIONSOLVER_HPP

#include "CustomExceptions.hpp"
#include "probleminstances/GeneralPerformanceOptimizationInstance.hpp"
#include "solver/GeneralSolver.hpp"
#include "solver/simulation-based/RoutingSolver.hpp"

#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>
#include <string_view>

namespace cda_rail::solver::simulation_based {
/**
 * @brief The search methods of the simulation-based solver, see
 *        RoutingSolver.
 */
enum class SearchMethod : std::uint8_t {
  Random       = 0,
  RandomLocal  = 1,
  Greedy       = 2,
  Grasp        = 3,
  Genetic      = 4,
  GeneticLocal = 5,
};
/** @brief The name of @p method, as it is reported and parsed. */
constexpr std::string search_method_to_string(SearchMethod method) {
  switch (method) {
  case SearchMethod::Random:
    return "Random";
  case SearchMethod::RandomLocal:
    return "RandomLocal";
  case SearchMethod::Greedy:
    return "Greedy";
  case SearchMethod::Grasp:
    return "Grasp";
  case SearchMethod::Genetic:
    return "Genetic";
  case SearchMethod::GeneticLocal:
    return "GeneticLocal";
  default:
    throw cda_rail::exceptions::ConsistencyException("Unknown search method");
  }
}

/**
 * @brief What the simulation of the solver covers.
 *
 * As in the moving block MIP, see mip_based::ModelDetailMovingBlock, every
 * train has to leave the network at most `max_exit_delay` seconds after its
 * scheduled exit time. The default is smaller than the one of the MIP, since
 * the random speed targets are spread over this whole time, see
 * random_routing_solution, so that a long horizon slows the search down.
 */
struct ModelDetailMBSimulation {
  double max_exit_delay = 60.0 * 60.0; // one hour
};

/**
 * @brief How the solver searches, see RoutingSolver.
 *
 * Except for the genetic algorithms, the search methods repeat their rounds
 * until the time limit is reached or the best solution has not improved for
 * `max_stall_time` seconds. A non-positive `max_stall_time` disables the
 * latter, in which case a time limit is needed. Without a `seed`, the random
 * engine is seeded by the current time.
 */
struct SolverStrategyMBSimulation {
  SearchMethod            search_method  = SearchMethod::Greedy;
  int                     max_stall_time = 10;
  LocalParams             local_params{};
  GreedyParams            greedy_params{};
  GeneticParams           genetic_params{};
  std::optional<uint32_t> seed{};
};
} // namespace cda_rail::solver::simulation_based

namespace cda_rail::solver::simulation_based {
/**
 * @brief Routes the trains of a moving block instance by searching decisions
 *        of a microscopic simulation.
 *
 * The approach is the work of Severin Lochschmidt, see "Towards Optimal Train
 * Routing Using Microscopic Simulation on Moving Block Controlled Networks"
 * (FedCSIS 2025), and was adapted to the moving block instances and the
 * objective of the other moving block solvers.
 *
 * Every train is described by speed targets and switch directions, see
 * RoutingSolution, from which its trajectory is simulated in time steps of one
 * second, see TrainTrajectory. The trains are simulated independently of each
 * other, and conflicts under moving block are penalized, see ScoreSet. The
 * search methods look for the decisions with the best score, see
 * RoutingSolver.
 *
 * Only solutions without any penalty are returned. Since the search is
 * heuristic, it cannot prove optimality or infeasibility. Every train has to
 * enter at an integral time.
 */
class GenPOMovingBlockSimulationSolver
    : public GeneralSolver<
          instances::GeneralPerformanceOptimizationInstance,
          instances::SolGeneralPerformanceOptimizationInstance> {
public:
  /** @brief Constructs a solver without instance. */
  GenPOMovingBlockSimulationSolver() = default;
  /**
   * @brief Constructs the solver from a performance optimization instance.
   *
   * @param instance The performance optimization problem instance to solve.
   */
  explicit GenPOMovingBlockSimulationSolver(
      const instances::GeneralPerformanceOptimizationInstance& instance)
      : GeneralSolver(instance) {};
  /**
   * @brief Constructs the solver by loading an instance.
   *
   * @param instanceName The name of the instance.
   * @param instanceSubdirectory The subdirectory containing instance files.
   * @param working_directory The root working directory path.
   */
  GenPOMovingBlockSimulationSolver(
      std::string_view const       instanceName,
      std::string_view const       instanceSubdirectory,
      std::filesystem::path const& working_directory)
      : GeneralSolver(instanceName, instanceSubdirectory, working_directory) {}

  using GeneralSolver::solve;
  /**
   * @brief Solves the problem with the default model and strategy.
   *
   * @param time_limit Time limit in seconds (non-positive for no limit).
   * @param debug_input If true, enables debug logging.
   * @param overwrite_severity If true, overwrites the logging severity.
   * @return The best feasible solution found, if any.
   */
  [[nodiscard]] instances::SolGeneralPerformanceOptimizationInstance
  solve(int time_limit, bool debug_input, bool overwrite_severity) override {
    return solve({}, {}, {}, time_limit, debug_input, overwrite_severity);
  };

  /**
   * @brief Solves the problem with the given model, strategy, and export
   *        settings.
   *
   * If a feasible solution is found, its status is `Feasible` with lower
   * bound zero. Otherwise, the status is `Timeout`.
   *
   * @param model_detail_input What the simulation covers.
   * @param solver_strategy_input How the solver searches.
   * @param solution_settings_input Solution export settings.
   * @param time_limit Time limit in seconds (non-positive for no limit).
   * @param debug_input If true, enables debug logging.
   * @param overwrite_severity If true, overwrites the logging severity.
   * @return The best feasible solution found, if any.
   * @throws cda_rail::exceptions::ConsistencyException If the instance is
   *         inconsistent.
   * @throws cda_rail::exceptions::InvalidInputException If a search method
   *         that repeats its rounds has neither a time limit nor a maximal
   *         stall time, or if a train enters at a time that is not integral.
   */
  [[nodiscard]] instances::SolGeneralPerformanceOptimizationInstance
  solve(const ModelDetailMBSimulation&    model_detail_input,
        const SolverStrategyMBSimulation& solver_strategy_input,
        const GeneralSolutionSettings&    solution_settings_input,
        int time_limit = -1, bool debug_input = false,
        bool overwrite_severity = true);
};
} // namespace cda_rail::solver::simulation_based

#endif // CDA_RAIL_SOLVER_SIMULATION_BASED_GENPOMOVINGBLOCKSIMULATIONSOLVER_HPP
