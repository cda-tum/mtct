#include "options_mb_sim.hpp"

#include "CLI/CLI.hpp"
#include "Formatting.hpp"
#include "StringHelper.hpp"
#include "options_common.hpp"
#include "solver/simulation-based/GenPOMovingBlockSimulationSolver.hpp"

#include <chrono>
#include <cmath>
#include <map>
#include <plog/Log.h>
#include <string>

// The reinterpret_cast warnings are false positives stemming from the plog
// macros.
// NOLINTBEGIN(cppcoreguidelines-pro-type-reinterpret-cast,readability-inconsistent-ifelse-braces)

namespace {
using cda_rail::solver::simulation_based::SearchMethod;

const std::map<std::string, SearchMethod>& search_method_map() {
  static const std::map<std::string, SearchMethod> SEARCH_METHOD_MAP{
      {"Random", SearchMethod::Random},
      {"RandomLocal", SearchMethod::RandomLocal},
      {"Greedy", SearchMethod::Greedy},
      {"Grasp", SearchMethod::Grasp},
      {"Genetic", SearchMethod::Genetic},
      {"GeneticLocal", SearchMethod::GeneticLocal},
  };
  return SEARCH_METHOD_MAP;
}
} // namespace

void cda_rail::cli::add_mb_sim_options(CLI::App& app, MbSimSettings& settings) {
  // Register all CLI options for the moving-block simulation solver.
  //
  // The options are intentionally grouped by subsystem (model, solver,
  // local search, etc.) so users can discover related parameters together
  // and maintainers can extend one section without affecting others.

  // Model parameters: influence simulation model behavior and bounds.
  app.add_option("-x,--max-exit-delay", settings.max_exit_delay,
                 "Maximal delay (in seconds) with which a train is allowed "
                 "to leave the network compared to its scheduled exit "
                 "time. The random speed targets are spread over this time, "
                 "so a long one slows the search down.")
      ->check(CLI::NonNegativeNumber)
      ->capture_default_str()
      ->group("Model Parameters");

  // Solver parameters: control search strategy, stopping behavior, and RNG.
  app.add_option("-m,--search-method", settings.search_method,
                 "Search method. Currently supports 'Random', 'RandomLocal', "
                 "'Greedy', 'Grasp', 'Genetic', and 'GeneticLocal'.")
      ->transform(
          CLI::CheckedTransformer(search_method_map(), CLI::ignore_case))
      ->capture_default_str()
      ->group("Solver Parameters");
  app.add_option("--max-stall-time", settings.max_stall_time,
                 "Except for the genetic algorithms, the search stops once its "
                 "best solution has not improved for this many seconds. 0 "
                 "disables this, in which case a time limit is needed.")
      ->check(CLI::NonNegativeNumber)
      ->capture_default_str()
      ->group("Solver Parameters");
  app.add_option("--seed", settings.seed,
                 "Seed of the random engine. If unset, the current time is "
                 "used.")
      ->group("Solver Parameters");

  // Local-search parameters: tune neighborhood size and convergence behavior.
  app.add_option("--local-start-fraction",
                 settings.local_params.start_sampling_range_fraction,
                 "Fraction of the range of every decision by which the local "
                 "search perturbs it at first.")
      ->check(CLI::Range(0.0, 1.0))
      ->capture_default_str()
      ->group("Local Search Parameters");
  app.add_option("--local-abort-fraction",
                 settings.local_params.abort_sampling_range_fraction,
                 "The local search stops once the fraction by which it "
                 "perturbs the decisions is below this value.")
      ->check(CLI::PositiveNumber & CLI::Range(0.0, 1.0))
      ->capture_default_str()
      ->group("Local Search Parameters");
  app.add_option("--local-contraction", settings.local_params.contraction_coeff,
                 "Factor by which the local search shrinks the fraction after "
                 "a perturbation that does not improve the solution. Has to "
                 "be less than 1.")
      ->check(CLI::Range(0.0, std::nextafter(1.0, 0.0)))
      ->capture_default_str()
      ->group("Local Search Parameters");

  app.add_option("--greedy-train-stall-time", settings.greedy_train_stall_time,
                 "The greedy construction adds the next train once the best "
                 "routing of the current one has not improved for this many "
                 "milliseconds.")
      ->check(CLI::PositiveNumber)
      ->capture_default_str()
      ->group("Greedy Parameters");

  app.add_option("--genetic-population", settings.genetic_params.population,
                 "Population size of the genetic algorithms.")
      ->check(CLI::PositiveNumber)
      ->capture_default_str()
      ->group("Genetic Parameters");
  app.add_option("--genetic-generations", settings.genetic_params.gen_max,
                 "Maximal number of generations of the genetic algorithms.")
      ->check(CLI::PositiveNumber)
      ->capture_default_str()
      ->group("Genetic Parameters");
  app.add_option("--genetic-stall-generations",
                 settings.genetic_params.stall_max,
                 "The genetic algorithms stop once their best solution has not "
                 "improved for this many generations.")
      ->check(CLI::PositiveNumber)
      ->capture_default_str()
      ->group("Genetic Parameters");
  app.add_option("--genetic-elite", settings.genetic_params.n_elite,
                 "Number of the best solutions that the genetic algorithms "
                 "keep unchanged in every generation. At most the "
                 "population.")
      ->check(CLI::NonNegativeNumber)
      ->capture_default_str()
      ->group("Genetic Parameters");
  app.add_option("--genetic-crossover-fraction",
                 settings.genetic_params.xover_frac,
                 "Fraction of every generation of the genetic algorithms that "
                 "is generated by crossover. Has to be positive.")
      ->check(CLI::PositiveNumber & CLI::Range(0.0, 1.0))
      ->capture_default_str()
      ->group("Genetic Parameters");
  app.add_option("--genetic-mutation-rate", settings.genetic_params.mut_rate,
                 "Mutation rate of the genetic algorithms.")
      ->check(CLI::Range(0.0, 1.0))
      ->capture_default_str()
      ->group("Genetic Parameters");
  app.add_flag("--genetic-multithread", settings.genetic_params.is_multithread,
               "If this flag is set, the genetic algorithms evaluate their "
               "solutions in parallel.")
      ->group("Genetic Parameters");

  add_solving_options(app, settings.solving);
  add_export_options(app, settings.exporting, {});
  // The simulation steps of one second are internal, see SimulationInstance
  app.get_option("--evaluate")->needs("--evaluation-dt");
}

void cda_rail::cli::finalize_mb_sim_settings(MbSimSettings& settings) {
  if (settings.exporting.generate_identifier) {
    settings.exporting.parameter_identifier =
        hash_identifier(generate_mb_sim_identifier(settings));
  }
}

std::string
cda_rail::cli::generate_mb_sim_identifier(const MbSimSettings& settings) {
  const auto& local   = settings.local_params;
  const auto& genetic = settings.genetic_params;
  return concatenate_string_views({
      format_double(settings.max_exit_delay),
      "_",
      solver::simulation_based::search_method_to_string(settings.search_method),
      "_",
      std::to_string(settings.max_stall_time),
      "_",
      settings.seed.has_value() ? std::to_string(settings.seed.value())
                                : "random",
      "_",
      format_double(local.start_sampling_range_fraction),
      "_",
      format_double(local.abort_sampling_range_fraction),
      "_",
      format_double(local.contraction_coeff),
      "_",
      std::to_string(settings.greedy_train_stall_time),
      "_",
      std::to_string(genetic.population),
      "_",
      std::to_string(genetic.gen_max),
      "_",
      std::to_string(genetic.stall_max),
      "_",
      std::to_string(genetic.n_elite),
      "_",
      format_double(genetic.xover_frac),
      "_",
      format_double(genetic.mut_rate),
      "_",
      bool_to_str(genetic.is_multithread),
      "_",
      std::to_string(settings.solving.time_limit),
  });
}

void cda_rail::cli::log_mb_sim_settings(const MbSimSettings& settings,
                                        const std::string& working_directory) {
  const auto& local   = settings.local_params;
  const auto& genetic = settings.genetic_params;
  PLOGD << "Solver Settings";
  PLOGD << "  Maximal exit delay: " << settings.max_exit_delay;
  PLOGD << "  Search method: "
        << solver::simulation_based::search_method_to_string(
               settings.search_method);
  PLOGD << "  Maximal stall time: " << settings.max_stall_time;
  PLOGD << "  Seed: "
        << (settings.seed.has_value() ? std::to_string(settings.seed.value())
                                      : "current time");
  PLOGD << "  Local search start fraction: "
        << local.start_sampling_range_fraction;
  PLOGD << "  Local search abort fraction: "
        << local.abort_sampling_range_fraction;
  PLOGD << "  Local search contraction: " << local.contraction_coeff;
  PLOGD << "  Greedy stall time per train (ms): "
        << settings.greedy_train_stall_time;
  PLOGD << "  Genetic population: " << genetic.population;
  PLOGD << "  Genetic generations: " << genetic.gen_max;
  PLOGD << "  Genetic stall generations: " << genetic.stall_max;
  PLOGD << "  Genetic elite: " << genetic.n_elite;
  PLOGD << "  Genetic crossover fraction: " << genetic.xover_frac;
  PLOGD << "  Genetic mutation rate: " << genetic.mut_rate;
  PLOGD << "  Genetic multithreading: " << yes_no(genetic.is_multithread);
  log_solving_settings(settings.solving);
  log_export_settings(settings.exporting, working_directory);
}

cda_rail::solver::simulation_based::ModelDetailMBSimulation
cda_rail::cli::mb_sim_model_detail(const MbSimSettings& settings) {
  return {.max_exit_delay = settings.max_exit_delay};
}

cda_rail::solver::simulation_based::SolverStrategyMBSimulation
cda_rail::cli::mb_sim_solver_strategy(const MbSimSettings& settings) {
  return {
      .search_method  = settings.search_method,
      .max_stall_time = settings.max_stall_time,
      .local_params   = settings.local_params,
      .greedy_params =
          {
              .per_train_stall_time =
                  std::chrono::milliseconds(settings.greedy_train_stall_time),
          },
      .genetic_params = settings.genetic_params,
      .seed           = settings.seed,
  };
}

// NOLINTEND(cppcoreguidelines-pro-type-reinterpret-cast,readability-inconsistent-ifelse-braces)
