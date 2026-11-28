cmake_minimum_required(VERSION 3.8)
project(gazebo_sfm_plugin)

find_package(ament_cmake REQUIRED)
find_package(gazebo_dev REQUIRED)
find_package(gazebo REQUIRED)

add_library(PedestrianSFMPlugin SHARED src/PedestrianSFMPlugin.cpp)
target_include_directories(PedestrianSFMPlugin PRIVATE include)
target_include_directories(PedestrianSFMPlugin SYSTEM PRIVATE ${GAZEBO_INCLUDE_DIRS})
target_link_directories(PedestrianSFMPlugin PRIVATE ${GAZEBO_LIBRARY_DIRS})
target_link_libraries(PedestrianSFMPlugin ${GAZEBO_LIBRARIES})

install(TARGETS PedestrianSFMPlugin LIBRARY DESTINATION lib)
ament_package()
