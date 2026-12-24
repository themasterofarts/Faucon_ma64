cmake_minimum_required(VERSION 3.8)
project(faucon_drone)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)

set(AXIOM_GAZEBO_MODELS
  "${CMAKE_CURRENT_SOURCE_DIR}/axiom-fc/sim/models/gazebo"
)
if(NOT EXISTS "${AXIOM_GAZEBO_MODELS}/x500/model.sdf")
  message(FATAL_ERROR
    "Axiom-FC Gazebo models are missing. Initialize the axiom-fc submodule."
  )
endif()

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)
install(DIRECTORY "${AXIOM_GAZEBO_MODELS}/"
  DESTINATION share/${PROJECT_NAME}/models/gazebo
)

file(GLOB_RECURSE AXIOM_LINT_EXCLUDE_FILES
  CONFIGURE_DEPENDS
  LIST_DIRECTORIES false
  "${CMAKE_CURRENT_SOURCE_DIR}/axiom-fc/*.py"
  "${CMAKE_CURRENT_SOURCE_DIR}/axiom-fc/*.c"
  "${CMAKE_CURRENT_SOURCE_DIR}/axiom-fc/*.cc"
  "${CMAKE_CURRENT_SOURCE_DIR}/axiom-fc/*.cpp"
  "${CMAKE_CURRENT_SOURCE_DIR}/axiom-fc/*.cxx"
  "${CMAKE_CURRENT_SOURCE_DIR}/axiom-fc/*.h"
  "${CMAKE_CURRENT_SOURCE_DIR}/axiom-fc/*.hh"
  "${CMAKE_CURRENT_SOURCE_DIR}/axiom-fc/*.hpp"
  "${CMAKE_CURRENT_SOURCE_DIR}/axiom-fc/*.hxx"
)
list(APPEND AMENT_LINT_AUTO_FILE_EXCLUDE ${AXIOM_LINT_EXCLUDE_FILES})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
