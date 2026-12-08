add_library(
  ${PROJECT_NAME}
  ${PROJECT_SOURCE_DIR}/include/EOMHelper.hpp
  EOMHelper.cpp
  ${PROJECT_SOURCE_DIR}/include/StringHelper.hpp
  StringHelper.cpp
  ${PROJECT_SOURCE_DIR}/include/GeneralHelper.hpp
  GeneralHelper.cpp
  ${PROJECT_SOURCE_DIR}/include/Definitions.hpp
  ${PROJECT_SOURCE_DIR}/include/VSSModel.hpp
  ${PROJECT_SOURCE_DIR}/include/CustomExceptions.hpp
  ${PROJECT_SOURCE_DIR}/include/datastructure/RailwayNetwork.hpp
  datastructure/RailwayNetwork_helper.cpp
  datastructure/RailwayNetwork.cpp
  ${PROJECT_SOURCE_DIR}/include/datastructure/Train.hpp
  datastructure/Train.cpp
  ${PROJECT_SOURCE_DIR}/include/datastructure/Timetable.hpp
  datastructure/Timetable.cpp
  ${PROJECT_SOURCE_DIR}/include/datastructure/Station.hpp
  datastructure/Station.cpp
  ${PROJECT_SOURCE_DIR}/include/datastructure/Route.hpp
  datastructure/Route.cpp
  ${PROJECT_SOURCE_DIR}/include/probleminstances/GeneralProblemInstance.hpp
  probleminstances/GeneralProblemInstance.cpp
  ${PROJECT_SOURCE_DIR}/include/probleminstances/GeneralPerformanceOptimizationInstance.hpp
  probleminstances/GeneralPerformanceOptimizationInstance.cpp
  probleminstances/GeneralPerformanceOptimizationInstance_Evaluation.cpp
  ${PROJECT_SOURCE_DIR}/include/FixedSizeVector.hpp
  ${PROJECT_SOURCE_DIR}/include/MultiArray.hpp
  ${PROJECT_SOURCE_DIR}/include/solver/GeneralSolver.hpp
  ${PROJECT_SOURCE_DIR}/include/solver/mip-based/VSSGenTimetableSolver.hpp
  solver/mip-based/VSSGenTimetableSolver_general.cpp
  solver/mip-based/VSSGenTimetableSolver_fixedRoutes.cpp
  solver/mip-based/VSSGenTimetableSolver_freeRoutes.cpp
  solver/mip-based/VSSGenTimetableSolver_helper.cpp
  solver/mip-based/VSSGenTimetableSolver_MovingBlockInformation.cpp
  ${PROJECT_SOURCE_DIR}/include/solver/mip-based/GeneralMIPSolver.hpp
  ${PROJECT_SOURCE_DIR}/include/solver/mip-based/GenPOMovingBlockMIPSolver.hpp
  solver/mip-based/GenPOMovingBlockMIPSolver.cpp
  solver/mip-based/GenPOMovingBlockMIPSolver_SolutionExtraction.cpp
  solver/mip-based/GenPOMovingBlockMIPSolver_Lazy.cpp
  solver/mip-based/GenPOMovingBlockMIPSolver_WarmStart.cpp
  ${PROJECT_SOURCE_DIR}/include/simulator/GeneralSimulator.hpp
  simulator/GeneralSimulator.cpp
  ${PROJECT_SOURCE_DIR}/include/simulator/GreedySimulator.hpp
  simulator/GreedySimulator.cpp
  ${PROJECT_SOURCE_DIR}/include/simulator/EventSimulator.hpp
  simulator/EventSimulator.cpp
  ${PROJECT_SOURCE_DIR}/include/simulator/GreedyHeuristic.hpp
  simulator/GreedyHeuristic.cpp
  ${PROJECT_SOURCE_DIR}/include/solver/astar-based/GenPOMovingBlockAStarSolver.hpp
  solver/astar-based/GenPOMovingBlockAStarSolver.cpp
  ${PROJECT_SOURCE_DIR}/include/solver/astar-based/CompletionHeuristic.hpp
  solver/astar-based/CompletionHeuristic.cpp
  ${PROJECT_SOURCE_DIR}/include/solver/simulation-based/SimulationInstance.hpp
  solver/simulation-based/SimulationInstance.cpp
  ${PROJECT_SOURCE_DIR}/include/solver/simulation-based/RoutingSolution.hpp
  solver/simulation-based/RoutingSolution.cpp
  ${PROJECT_SOURCE_DIR}/include/solver/simulation-based/TrainTrajectory.hpp
  solver/simulation-based/TrainTrajectory.cpp
  ${PROJECT_SOURCE_DIR}/include/solver/simulation-based/TrainTrajectorySet.hpp
  solver/simulation-based/TrainTrajectorySet.cpp
  ${PROJECT_SOURCE_DIR}/include/solver/simulation-based/SolverResult.hpp
  solver/simulation-based/SolverResult.cpp
  ${PROJECT_SOURCE_DIR}/include/solver/simulation-based/RoutingSolver.hpp
  solver/simulation-based/RoutingSolver.cpp
  ${PROJECT_SOURCE_DIR}/include/solver/simulation-based/GenPOMovingBlockSimulationSolver.hpp
  solver/simulation-based/GenPOMovingBlockSimulationSolver.cpp)

# set include directories
target_include_directories(${PROJECT_NAME} PUBLIC ${PROJECT_SOURCE_DIR}/include ${PROJECT_BINARY_DIR}/include)
# target_include_directories(${PROJECT_NAME} PUBLIC ${gtest_SOURCE_DIR}/include) # for FRIEND_TEST usability

if(GUROBI_FOUND)
  target_include_directories(${PROJECT_NAME} PUBLIC ${GUROBI_INCLUDE_DIR})
  target_link_libraries(${PROJECT_NAME} PUBLIC Gurobi::GurobiCXX)
endif()

# add tinyxml2
add_subdirectory(${PROJECT_SOURCE_DIR}/extern/tinyxml2 extern/tinyxml2)
target_link_libraries(${PROJECT_NAME} PUBLIC project_options)
target_link_libraries(${PROJECT_NAME} PUBLIC tinyxml2::tinyxml2)

# add json
add_subdirectory(${PROJECT_SOURCE_DIR}/extern/json extern/json)
target_link_libraries(${PROJECT_NAME} PUBLIC nlohmann_json)

# add cli11
add_subdirectory(${PROJECT_SOURCE_DIR}/extern/cli11 extern/cli11)

# add openGA, which is header-only and only included by the simulation-based solver
target_include_directories(${PROJECT_NAME} SYSTEM PRIVATE ${PROJECT_SOURCE_DIR}/extern/openGA/src)

# add plog
add_subdirectory(${PROJECT_SOURCE_DIR}/extern/plog extern/plog)
target_link_libraries(${PROJECT_NAME} PUBLIC plog::plog)

# add gtest for FRIEND_TEST
add_subdirectory(${PROJECT_SOURCE_DIR}/extern/googletest extern/googletest)
target_link_libraries(${PROJECT_NAME} PUBLIC gtest)
