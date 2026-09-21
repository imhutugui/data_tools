set(KISS_MATCHER_PATH "${PROJECT_SOURCE_DIR}/thirdparty/kiss_matcher")
set(ROBIN_PATH "${PROJECT_SOURCE_DIR}/thirdparty/robin")
set(PMC_PATH "${PROJECT_SOURCE_DIR}/thirdparty/pmc")
set(FLANN_PATH "${PROJECT_SOURCE_DIR}/thirdparty/flann")
set(XENIUM_PATH "${PROJECT_SOURCE_DIR}/thirdparty/xenium")

include_directories(
    ${KISS_MATCHER_PATH}
    ${ROBIN_PATH}
    ${PMC_PATH}
    ${FLANN_PATH}
    ${XENIUM_PATH}
    ${EIGEN3_INCLUDE_DIRS}
)

find_package(OpenMP QUIET)

# lz4 - find manually (brew doesn't provide CMake config)
find_library(LZ4_LIBRARY lz4 REQUIRED)
find_path(LZ4_INCLUDE_DIR lz4.h
    PATHS /opt/homebrew/include /usr/local/include
)
if(LZ4_INCLUDE_DIR)
    include_directories(${LZ4_INCLUDE_DIR})
endif()

function(legkilo_enable_openmp target)
    if(OpenMP_CXX_FOUND)
        target_link_libraries(${target} PUBLIC OpenMP_CXX_IFACE)
    endif()
endfunction()

# pmc library
add_library(pmc STATIC
    ${PMC_PATH}/pmc_heu.cpp
    ${PMC_PATH}/pmc_maxclique.cpp
    ${PMC_PATH}/pmcx_maxclique.cpp
    ${PMC_PATH}/pmcx_maxclique_basic.cpp
    ${PMC_PATH}/pmc_cores.cpp
    ${PMC_PATH}/pmc_utils.cpp
    ${PMC_PATH}/pmc_graph.cpp
    ${PMC_PATH}/pmc_clique_utils.cpp
)
target_include_directories(pmc PUBLIC ${PMC_PATH} ${PMC_PATH}/include)
set_property(TARGET pmc PROPERTY POSITION_INDEPENDENT_CODE ON)
target_link_libraries(pmc PUBLIC ${CMAKE_THREAD_LIBS_INIT})
legkilo_enable_openmp(pmc)

# robin library
add_library(robin STATIC
    ${ROBIN_PATH}/src/core.cpp
    ${ROBIN_PATH}/src/graph_core.cpp
    ${ROBIN_PATH}/src/graph_solvers.cpp
    ${ROBIN_PATH}/src/pkc.cpp
    ${ROBIN_PATH}/src/problems.cpp
    ${ROBIN_PATH}/src/robin.cpp
    ${ROBIN_PATH}/src/utils.cpp
)
target_include_directories(robin PUBLIC ${ROBIN_PATH} ${ROBIN_PATH}/include ${XENIUM_PATH} ${PMC_PATH} ${EIGEN3_INCLUDE_DIRS})
target_link_libraries(robin PUBLIC pmc)
set_property(TARGET robin PROPERTY POSITION_INDEPENDENT_CODE ON)
legkilo_enable_openmp(robin)

# kiss_matcher library
add_library(kiss_matcher STATIC
    ${KISS_MATCHER_PATH}/core/kiss_matcher/ROBINMatching.cpp
    ${KISS_MATCHER_PATH}/core/kiss_matcher/FasterPFH.cpp
    ${KISS_MATCHER_PATH}/core/kiss_matcher/KISSMatcher.cpp
    ${KISS_MATCHER_PATH}/core/kiss_matcher/GncSolver.cpp
)
target_include_directories(kiss_matcher PUBLIC ${KISS_MATCHER_PATH} ${KISS_MATCHER_PATH}/core ${ROBIN_PATH} ${PMC_PATH} ${FLANN_PATH} ${XENIUM_PATH} ${EIGEN3_INCLUDE_DIRS})
target_link_libraries(kiss_matcher PUBLIC robin)
set_property(TARGET kiss_matcher PROPERTY POSITION_INDEPENDENT_CODE ON)
legkilo_enable_openmp(kiss_matcher)
target_link_libraries(kiss_matcher PUBLIC TBB::tbb ${LZ4_LIBRARY} ${CMAKE_THREAD_LIBS_INIT})
