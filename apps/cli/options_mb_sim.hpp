#ifndef CDA_RAIL_CLI_OPTIONS_MB_SIM_HPP
#define CDA_RAIL_CLI_OPTIONS_MB_SIM_HPP

#include "CLI/CLI.hpp"
#include "options_common.hpp"
#include "solver/simulation-based/GenPOMovingBlockSimulationSolver.hpp"
#include "solver/simulation-based/RoutingSolver.hpp"

#include <cstdint>
#include <optional>
#include <string>

namespace cda_rail::cli {

/**
 * @brief Every setting of the simulation-based moving block solver.
 *
 * Shared by `rail_gen_po_moving_block_simulation_testing` and the
 * `solve mb-sim` subcommand of `rail_cli`. The defaults are those of the
 * solver.
 */
struct MbSimSettings {
  double max_exit_delay{
      solver::simulation_based::ModelDetailMBSimulation{}.max_exit_delay,
  };
  solver::simulation_based::SearchMethod search_method{
      solver::simulation_based::SolverStrategyMBSimulation{}.search_method,
  };
  int max_stall_time{
      solver::simulation_based::SolverStrategyMBSimulation{}.max_stall_time,
  };
  std::optional<uint32_t>               seed{};
  solver::simulation_based::LocalParams local_params{};
  int64_t                               greedy_train_stall_time{
      solver::simulation_based::GreedyParams{}.per_train_stall_time.count(),
  };
  solver::simulation_based::GeneticParams genetic_params{};

  SolvingSettings solving{};
  ExportSettings  exporting{};
};

/** @brief Adds every option of the simulation-based solver to @p app. */
void add_mb_sim_options(CLI::App& app, MbSimSettings& settings);
/** @brief Generates the parameter identifier if it was asked for. */
void finalize_mb_sim_settings(MbSimSettings& settings);
/**
 * @brief All settings, whose hash `--generate-parameter-identifier` uses as
 * identifier, see hash_identifier.
 */
[[nodiscard]] std::string
generate_mb_sim_identifier(const MbSimSettings& settings);
/** @brief Logs the settings, as the apps do before they solve. */
void log_mb_sim_settings(const MbSimSettings& settings,
                         const std::string&   working_directory);

/** @brief The model settings handed to the solver. */
[[nodiscard]] solver::simulation_based::ModelDetailMBSimulation
mb_sim_model_detail(const MbSimSettings& settings);
/** @brief The solver strategy handed to the solver. */
[[nodiscard]] solver::simulation_based::SolverStrategyMBSimulation
mb_sim_solver_strategy(const MbSimSettings& settings);

} // namespace cda_rail::cli

#endif // CDA_RAIL_CLI_OPTIONS_MB_SIM_HPP
