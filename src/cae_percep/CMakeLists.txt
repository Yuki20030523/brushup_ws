cmake_minimum_required(VERSION 3.8)
project(cae_percep)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
  # add_compile_options(-g -O0) #DEBUG build
  add_compile_options(-O3 -DNDEBUG) #RELEASE build
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_geometry_msgs)
find_package(tf2)
find_package(tf2_ros)
find_package(ament_index_cpp REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED)

# add_library(CAELib src/cae.cpp)

add_executable(cae_percep src/cae_percep.cpp src/cae.cpp src/pca.c src/pathplanning.cpp src/controller.cpp)
ament_target_dependencies(
  cae_percep 
  rclcpp 
  std_msgs 
  sensor_msgs 
  visualization_msgs 
  geometry_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  cv_bridge
  OpenCV
  ament_index_cpp
)

target_link_libraries(cae_percep
    # CAELib 
    lapack
    f2c
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # uncomment the line when a copyright and license is not present in all source files
  #set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # uncomment the line when this package is not in a git repo
  #set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

install(TARGETS
  cae_percep
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)
# use_tf
install(DIRECTORY rviz
  DESTINATION share/${PROJECT_NAME}
)

# # Pythonスクリプトをインストール
# install(DIRECTORY
#   scripts/
#   DESTINATION share/${PROJECT_NAME}/scripts
#   FILES_MATCHING PATTERN "*.py" # .py ファイルのみを対象とする
# )

install(PROGRAMS
  scripts/plot_atc_realtime.py
  # 他にもscriptsディレクトリに実行したいPythonスクリプトがあればここに追加
  DESTINATION lib/${PROJECT_NAME}
)

install(FILES
  scripts/plot_atc_time_from_log.py
  DESTINATION share/${PROJECT_NAME}/scripts
  PERMISSIONS OWNER_READ OWNER_WRITE OWNER_EXECUTE GROUP_READ GROUP_EXECUTE WORLD_READ WORLD_EXECUTE
)

# ラージメモリモデルを有効にするコンパイルオプションを追加
target_compile_options(cae_percep PRIVATE -mcmodel=large)

ament_target_dependencies(
  cae_percep 
  rclcpp 
  std_msgs 
  sensor_msgs 
  visualization_msgs 
  geometry_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  cv_bridge
  OpenCV
  ament_index_cpp
)

ament_package()