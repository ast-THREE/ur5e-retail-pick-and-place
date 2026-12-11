cmake_minimum_required(VERSION 3.16)
project(wipro_suction)

find_package(ament_cmake REQUIRED)
find_package(gz_sim_vendor REQUIRED)
find_package(gz_transport_vendor REQUIRED)
find_package(gz_msgs_vendor REQUIRED)
find_package(gz_plugin_vendor REQUIRED)
find_package(gz-sim8 REQUIRED)
find_package(gz-transport13 REQUIRED)
find_package(gz-msgs10 REQUIRED)
find_package(gz-plugin2 REQUIRED COMPONENTS register)

add_library(wipro_suction_system SHARED src/suction_system.cpp)
target_compile_features(wipro_suction_system PRIVATE cxx_std_17)
target_compile_options(wipro_suction_system PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(wipro_suction_system PRIVATE
  gz-sim8::gz-sim8
  gz-transport13::gz-transport13
  gz-msgs10::gz-msgs10
  gz-plugin2::register
)
install(TARGETS wipro_suction_system LIBRARY DESTINATION lib)
install(DIRECTORY config urdf DESTINATION share/${PROJECT_NAME})
ament_environment_hooks(env-hooks/plugin-path.dsv.in)
ament_package()
