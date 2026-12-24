cmake_minimum_required(VERSION 3.8)
project(faucon_drone)

set(CMAKE_C_STANDARD 99)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(actuator_msgs REQUIRED)

set(AXIOM_GAZEBO_MODELS
  "${CMAKE_CURRENT_SOURCE_DIR}/axiom-fc/sim/models/gazebo"
)
set(AXIOM_FIRMWARE_ROOT
  "${CMAKE_CURRENT_SOURCE_DIR}/axiom-fc/firmware"
)
if(NOT EXISTS "${AXIOM_GAZEBO_MODELS}/x500/model.sdf")
  message(FATAL_ERROR
    "Axiom-FC Gazebo models are missing. Initialize the axiom-fc submodule."
  )
endif()
if(NOT EXISTS "${AXIOM_FIRMWARE_ROOT}/src/axm_mixer.c")
  message(FATAL_ERROR
    "Axiom-FC firmware sources are missing. Initialize the axiom-fc submodule."
  )
endif()

add_library(axiom_mixer STATIC "${AXIOM_FIRMWARE_ROOT}/src/axm_mixer.c")
target_include_directories(axiom_mixer PUBLIC "${AXIOM_FIRMWARE_ROOT}/include")
target_compile_options(axiom_mixer PRIVATE -Wall -Wextra)
target_link_libraries(axiom_mixer PUBLIC m)

add_executable(axm_mixer_test_node src/axm_mixer_test_node.cpp)
target_link_libraries(axm_mixer_test_node axiom_mixer)
ament_target_dependencies(axm_mixer_test_node rclcpp actuator_msgs)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)
install(DIRECTORY "${AXIOM_GAZEBO_MODELS}/"
  DESTINATION share/${PROJECT_NAME}/models/gazebo
)
install(TARGETS axm_mixer_test_node
  DESTINATION lib/${PROJECT_NAME}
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
