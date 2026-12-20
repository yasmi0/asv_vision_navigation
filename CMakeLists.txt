cmake_minimum_required(VERSION 3.8)
project(asv_vision_navigation)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

# ===== Launch =====
install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

# ===== Model =====
install(DIRECTORY model
  DESTINATION share/${PROJECT_NAME}
)

# ===== World =====
install(DIRECTORY world
  DESTINATION share/${PROJECT_NAME}
)

# ===== Config =====
install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)

# ===== Python scripts =====
install(PROGRAMS
  scripts/config.py
  scripts/cube_finish.py
  scripts/cube_mission.py
  scripts/cube_motion.py
  scripts/cube_percept.py
  scripts/debug_view.py
  scripts/gate_map.py
  scripts/gate_nav.py
  scripts/gate_plan.py
  scripts/gate_safety.py
  scripts/ground_truth_tf.py
  scripts/main.py
  scripts/mission.py
  scripts/planner.py
  scripts/utils.py
  scripts/vision.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()