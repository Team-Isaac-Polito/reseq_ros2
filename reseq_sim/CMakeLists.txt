cmake_minimum_required(VERSION 3.8)
project(reseq_sim)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)

# Gazebo Harmonic (vendor packages on Jazzy)
find_package(gz_sim_vendor QUIET)
find_package(gz_plugin_vendor QUIET)
find_package(gz_transport_vendor QUIET)
find_package(gz_msgs_vendor QUIET)
find_package(gz-sim8 REQUIRED)
find_package(gz-plugin2 REQUIRED COMPONENTS register)
find_package(gz-transport13 REQUIRED)
find_package(gz-msgs10 REQUIRED)

# Gazebo plugin: pitch joint torque on/off (S2/S3)
add_library(reseq_joint_torque_switch SHARED src/joint_torque_switch.cpp)
target_compile_features(reseq_joint_torque_switch PRIVATE cxx_std_17)
target_link_libraries(reseq_joint_torque_switch
  gz-sim8::core
  gz-plugin2::register
  gz-transport13::core
  gz-msgs10::core
)
install(TARGETS reseq_joint_torque_switch DESTINATION lib)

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

foreach(dir config launch worlds)
  install(DIRECTORY ${dir}/
    DESTINATION share/${PROJECT_NAME}/${dir})
endforeach(dir)

