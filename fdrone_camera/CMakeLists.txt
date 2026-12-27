cmake_minimum_required(VERSION 3.8)
project(fdrone_camera)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(image_transport REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc)

add_library(ipm_core STATIC
        src/ipm.cpp
)

target_include_directories(ipm_core PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/include
        ${OpenCV_INCLUDE_DIRS}
)

target_compile_features(ipm_core PUBLIC cxx_std_17)

target_link_libraries(ipm_core
        ${OpenCV_LIBS}
)

add_executable(ipm_node
        src/main.cpp
        src/ipm_node.cpp
)
target_include_directories(ipm_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_compile_features(ipm_node PUBLIC c_std_99 cxx_std_17)  # Require C99 and C++17
target_link_libraries(ipm_node
        ipm_core
)
ament_target_dependencies(
  ipm_node
  "rclcpp"
  "sensor_msgs"
  "cv_bridge"
  "image_transport"
)

install(TARGETS ipm_node
  DESTINATION lib/${PROJECT_NAME})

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
install(
        DIRECTORY
        launch
        config
        test_data
        DESTINATION share/${PROJECT_NAME}
)
ament_package()
