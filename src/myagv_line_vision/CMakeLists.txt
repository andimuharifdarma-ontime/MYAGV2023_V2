cmake_minimum_required(VERSION 3.8)
project(myagv_line_vision)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -O2)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(myagv_interfaces REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs videoio objdetect aruco)

add_library(myagv_line_vision_core
  src/line_aruco_detector.cpp
)
target_include_directories(myagv_line_vision_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${OpenCV_INCLUDE_DIRS}
)
target_link_libraries(myagv_line_vision_core
  ${OpenCV_LIBS}
)

add_executable(line_vision_node
  src/line_vision_node.cpp
)
target_include_directories(line_vision_node PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  ${OpenCV_INCLUDE_DIRS}
)
target_link_libraries(line_vision_node
  myagv_line_vision_core
  ${OpenCV_LIBS}
)
ament_target_dependencies(line_vision_node
  rclcpp
  myagv_interfaces
)

install(TARGETS
  myagv_line_vision_core
  line_vision_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_vision_logic test/test_vision_logic.cpp)
  if(TARGET test_vision_logic)
    target_include_directories(test_vision_logic PRIVATE
      $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    )
  endif()

  ament_add_gtest(test_line_aruco_detector test/test_line_aruco_detector.cpp)
  if(TARGET test_line_aruco_detector)
    target_include_directories(test_line_aruco_detector PRIVATE
      $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
      ${OpenCV_INCLUDE_DIRS}
    )
    target_link_libraries(test_line_aruco_detector
      myagv_line_vision_core
      ${OpenCV_LIBS}
    )
  endif()
endif()

ament_package()
