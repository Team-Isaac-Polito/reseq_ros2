cmake_minimum_required(VERSION 3.5)
project(reseq_arm_mk2)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclpy REQUIRED)

foreach(dir config launch meshes urdf viz)
  install(DIRECTORY ${dir}/
    DESTINATION share/${PROJECT_NAME}/${dir})
endforeach()

ament_python_install_package(${PROJECT_NAME})
ament_python_install_package(kdl_parser_py)

install(PROGRAMS
  "reseq_arm_mk2/cartesian_arm_controller.py"
  "reseq_arm_mk2/coordinate_controller.py"
  "reseq_arm_mk2/moveit_controller.py"
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  # Unit tests of the Cartesian controller math (IK, Jacobian, limits, modes)
  ament_add_pytest_test(test_cartesian_arm_controller_modes
    test/test_cartesian_arm_controller_modes.py
    TIMEOUT 120
  )
  set_tests_properties(test_cartesian_arm_controller_modes PROPERTIES LABELS "unit")
endif()

ament_package()
