#include "CLI/CLI.hpp"
#include "options_common.hpp"
#include "options_mb_sim.hpp"
#include "plog/Init.h"
#include "plog/Logger.h"
#include "plog/Severity.h"
#include "solver/simulation-based/GenPOMovingBlockSimulationSolver.hpp"

#include <plog/Appenders/ColorConsoleAppender.h>
#include <plog/Formatters/TxtFormatter.h>
#include <plog/Log.h>

// Every option of this app is defined in apps/cli/options_mb_sim.hpp, so that
// the 'solve mb-sim' subcommand of rail_cli offers the very same settings and
// the two cannot drift apart.

// NOLINTBEGIN(cppcoreguidelines-pro-type-reinterpret-cast,readability-inconsistent-ifelse-braces,cppcoreguidelines-pro-bounds-array-to-pointer-decay,bugprone-exception-escape)

int main(int argc, char** argv) {
  // Only log to console using std::cerr and std::cout respectively unless
  // initialized differently
  if (plog::get() == nullptr) {
    static plog::ColorConsoleAppender<plog::TxtFormatter> console_appender;
    plog::init(plog::debug, &console_appender);
  }

  CLI::App app{"Moving Block Optimization using a Simulation-Based Search"};
  argv = app.ensure_utf8(argv);
  app.option_defaults()->multi_option_policy(CLI::MultiOptionPolicy::Throw);

  cda_rail::cli::InstanceSettings instance_settings;
  cda_rail::cli::MbSimSettings    settings;
  cda_rail::cli::add_instance_options(app, instance_settings);
  cda_rail::cli::add_mb_sim_options(app, settings);

  CLI11_PARSE(app, argc, argv);

  cda_rail::cli::finalize_mb_sim_settings(settings);

  // ----------------------
  // PRINT SETTINGS
  // ----------------------

  PLOGD << "The following parameters were passed:";
  cda_rail::cli::log_instance_settings(instance_settings);
  cda_rail::cli::log_mb_sim_settings(settings,
                                     instance_settings.working_directory);

  cda_rail::solver::simulation_based::GenPOMovingBlockSimulationSolver solver(
      instance_settings.instance_name, instance_settings.instance_subdirectory,
      instance_settings.working_directory);

  // --------------
  // SOLVE
  // --------------

  PLOGI << "Solving...";

  // NOLINTNEXTLINE(clang-diagnostic-unused-result)
  auto const solution = solver.solve(
      cda_rail::cli::mb_sim_model_detail(settings),
      cda_rail::cli::mb_sim_solver_strategy(settings),
      cda_rail::cli::general_solution_settings(
          settings.exporting, instance_settings.working_directory),
      settings.solving.time_limit, settings.solving.debug_output, true);

  cda_rail::cli::log_solution_status(solution.get_status(), solution.get_obj());
  cda_rail::cli::log_solution_evaluation(solution);
}

// NOLINTEND(cppcoreguidelines-pro-type-reinterpret-cast,readability-inconsistent-ifelse-braces,cppcoreguidelines-pro-bounds-array-to-pointer-decay,bugprone-exception-escape)
