cmake_minimum_required(VERSION 3.8)
project(opencv_tutorial)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(image_transport REQUIRED)
find_package(OpenCV REQUIRED)


add_executable(image_loader src/image_loader.cpp)
target_include_directories(image_loader PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(image_loader PUBLIC c_std_99 cxx_std_17) 
ament_target_dependencies(
  image_loader
  "rclcpp"
  "std_msgs"
  "sensor_msgs"
  "cv_bridge"
  "image_transport"
  "OpenCV"
)

add_executable(binary_threshold src/binary_threshold.cpp)
target_include_directories(binary_threshold PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(binary_threshold PUBLIC c_std_99 cxx_std_17) 
ament_target_dependencies(
  binary_threshold
  "rclcpp"
  "std_msgs"
  "sensor_msgs"
  "cv_bridge"
  "image_transport"
  "OpenCV"
)

add_executable(red_color_detection src/red_color_detection.cpp)
target_include_directories(red_color_detection PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(red_color_detection PUBLIC c_std_99 cxx_std_17) 
ament_target_dependencies(
  red_color_detection
  "rclcpp"
  "std_msgs"
  "sensor_msgs"
  "cv_bridge"
  "image_transport"
  "OpenCV"
)

add_executable(image_sharpen src/image_sharpen.cpp)
target_include_directories(image_sharpen PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(image_sharpen PUBLIC c_std_99 cxx_std_17) 
ament_target_dependencies(
  image_sharpen
  "rclcpp"
  "std_msgs"
  "sensor_msgs"
  "cv_bridge"
  "image_transport"
  "OpenCV"
)

add_executable(edge_detection src/edge_detection.cpp)
target_include_directories(edge_detection PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(edge_detection PUBLIC c_std_99 cxx_std_17) 
ament_target_dependencies(
  edge_detection
  "rclcpp"
  "std_msgs"
  "sensor_msgs"
  "cv_bridge"
  "image_transport"
  "OpenCV"
)

add_executable(shape_detection src/shape_detection.cpp)
target_include_directories(shape_detection PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(shape_detection PUBLIC c_std_99 cxx_std_17) 
ament_target_dependencies(
  shape_detection
  "rclcpp"
  "std_msgs"
  "sensor_msgs"
  "cv_bridge"
  "image_transport"
  "OpenCV"
)

install(TARGETS
  image_loader
  binary_threshold
  red_color_detection
  image_sharpen
  edge_detection
  shape_detection
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY 
  launch 
  config
  DESTINATION share/${PROJECT_NAME}/
) 

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
