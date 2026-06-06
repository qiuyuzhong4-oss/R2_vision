cmake_minimum_required(VERSION 3.11)
project(small_gicp_relocalization)

## Use C++14
set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

## By adding -Wall and -Werror, the compiler does not ignore warnings anymore,
## enforcing cleaner code.
# add_definitions(-Wall -Werror)

## Export compile commands for clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

#######################
## Find dependencies ##
#######################

find_package(ament_cmake_auto REQUIRED)
find_package(OpenMP REQUIRED)
ament_auto_find_build_dependencies()

# Add small_gicp dependency. Prefer the vendored copy so this package can build
# in offline field environments; fall back to FetchContent only when it is absent.
set(SMALL_GICP_VENDOR_DIR "${CMAKE_CURRENT_SOURCE_DIR}/third_party/small_gicp")
if(EXISTS "${SMALL_GICP_VENDOR_DIR}/CMakeLists.txt")
  set(BUILD_TESTS OFF CACHE BOOL "Build small_gicp tests" FORCE)
  set(BUILD_EXAMPLES OFF CACHE BOOL "Build small_gicp examples" FORCE)
  set(BUILD_BENCHMARKS OFF CACHE BOOL "Build small_gicp benchmarks" FORCE)
  set(BUILD_PYTHON_BINDINGS OFF CACHE BOOL "Build small_gicp Python bindings" FORCE)
  set(BUILD_WITH_PCL OFF CACHE BOOL "Build small_gicp with PCL" FORCE)
  set(BUILD_WITH_TBB OFF CACHE BOOL "Build small_gicp with TBB" FORCE)
  set(BUILD_WITH_FAST_GICP OFF CACHE BOOL "Build small_gicp with fast_gicp" FORCE)
  set(BUILD_WITH_IRIDESCENCE OFF CACHE BOOL "Build small_gicp with Iridescence" FORCE)
  add_subdirectory("${SMALL_GICP_VENDOR_DIR}" "${CMAKE_CURRENT_BINARY_DIR}/small_gicp")
else()
  include(FetchContent)
  set(FETCHCONTENT_UPDATES_DISCONNECTED_SMALL_GICP ON CACHE BOOL
    "Skip network update checks for the populated small_gicp dependency" FORCE)
  fetchcontent_declare(
    small_gicp
    GIT_REPOSITORY https://github.com/koide3/small_gicp.git
    GIT_TAG 78f2e7a221720625eb95271ad9da21a04fb77f86
  )
  fetchcontent_makeavailable(small_gicp)
endif()

###########
## Build ##
###########

ament_auto_add_library(${PROJECT_NAME} SHARED
  DIRECTORY src
)

target_link_libraries(${PROJECT_NAME} OpenMP::OpenMP_CXX small_gicp)

rclcpp_components_register_node(${PROJECT_NAME}
  PLUGIN small_gicp_relocalization::SmallGicpRelocalizationNode
  EXECUTABLE ${PROJECT_NAME}_node
)

#############
## Testing ##
#############

if(BUILD_TESTING)
  set(ament_cmake_clang_format_CONFIG_FILE "${CMAKE_SOURCE_DIR}/.clang-format")
  set(ament_cmake_clang_tidy_CONFIG_FILE "${CMAKE_SOURCE_DIR}/.clang-tidy")
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

#############
## Install ##
#############

ament_auto_package(
  USE_SCOPED_HEADER_INSTALL_DIR
  INSTALL_TO_SHARE
  launch
)
