cmake_minimum_required(VERSION 3.8)
project(syncai_mapping)

# Unoptimised, iSAM2 + loop GICP + the map merge cannot keep up on the Jetson.
# Default to Release, but let an explicit CMAKE_BUILD_TYPE through.
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

# Carried over from upstream; the map-cloud merge runs on a raw std::thread.
set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -fexceptions")
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -pthread -fexceptions")

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-O3)
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(message_filters REQUIRED)
# pgo_node locates the clean_map executable it spawns through the package index.
find_package(ament_index_cpp REQUIRED)
# StartMapping / ResumeMapping / SaveMaps / ResetMapping (served) and ResetLIO
# (client).
find_package(syncai_common REQUIRED)

# GTSAM: source-built into /usr/local by the Dockerfile, no rosdep key (see
# package.xml). Eigen / PCL are found explicitly for ${PCL_LIBRARIES} and the
# include dirs GTSAM's headers need.
find_package(GTSAM REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED)
# Loop verification (RegistrationPCL). A plain cmake package from
# src/third-party, ordered first by <depend>small_gicp</depend>.
find_package(small_gicp REQUIRED)
# clean_map: voxel keys, ray traversal and the optional octomap.bt. From apt
# (ros-humble-octomap): a source checkout would also build octovis and
# dynamicEDT3D.
find_package(octomap REQUIRED)
# clean_map's map_rgb.pcd: decoding the camera frames saved with the keyframes.
find_package(OpenCV REQUIRED COMPONENTS core imgcodecs imgproc)
# The map_cloud_file notice, map_clean.recipe.json and sessions.json.
# Header-only, from apt.
find_package(nlohmann_json 3.2.0 REQUIRED)

set(SYNCAI_MAPPING_DEPS
  rclcpp
  std_msgs
  sensor_msgs
  nav_msgs
  geometry_msgs
  visualization_msgs
  tf2_ros
  pcl_conversions
  message_filters
  syncai_common
)

# ---- The post-save map cleaning: sidecar, cleaner, CLI ------------------------
# Split so pgo_node links neither OctoMap nor the ray-cast: it only writes the
# "converting" sidecar and spawns clean_map.
add_library(dynamic_removal_recipe STATIC src/dynamic_removal/recipe.cpp)
target_include_directories(dynamic_removal_recipe PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(dynamic_removal_recipe PRIVATE nlohmann_json::nlohmann_json)

# sessions.json, where each mapping run begins in poses.txt, and images.json,
# the camera frames kept with the keyframes. Their own library because both
# sides of a save read them: pgos (resume_mapping) and the cleaner, which must
# not link the pose graph.
add_library(map_sessions STATIC src/pgos/sessions.cpp src/pgos/keyframe_images.cpp)
target_include_directories(map_sessions PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(map_sessions PRIVATE nlohmann_json::nlohmann_json)

add_library(dynamic_removal STATIC
  src/dynamic_removal/colorize.cpp
  src/dynamic_removal/remover.cpp)
target_include_directories(dynamic_removal PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${OCTOMAP_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIR}
  ${PCL_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS})
target_link_libraries(dynamic_removal PUBLIC
  ${OCTOMAP_LIBRARIES} ${PCL_LIBRARIES} ${OpenCV_LIBS} map_sessions)

add_executable(clean_map src/apps/clean_map.cpp)
target_link_libraries(clean_map dynamic_removal dynamic_removal_recipe)

# ---- Ground patches: the console's octomap_edits.json applied to octomap.bt --
# Its own library: OctoMap and JSON, no PCL, so the tool builds standalone.
add_library(dynamic_removal_edits STATIC src/dynamic_removal/edits.cpp)
target_include_directories(dynamic_removal_edits PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${OCTOMAP_INCLUDE_DIRS})
target_link_libraries(dynamic_removal_edits
  PUBLIC ${OCTOMAP_LIBRARIES}
  PRIVATE nlohmann_json::nlohmann_json)

# The sidecar reader too: the tool takes its clearance from the map's own
# map_clean.recipe.json (the standard library and JSON, still no PCL).
add_executable(apply_octomap_edits src/apps/apply_octomap_edits.cpp)
target_link_libraries(apply_octomap_edits dynamic_removal_edits dynamic_removal_recipe)

# ---- pgo_node: the online pose graph (mapping session) ----------------------
# The pose graph is ROS-free, so the unit tests link it too.
add_library(pgos STATIC
  src/pgos/commons.cpp
  src/pgos/last_pose_file.cpp
  src/pgos/map_reader.cpp
  src/pgos/map_writer.cpp
  src/pgos/pose_graph_optimizer.cpp
  src/pgos/registration.cpp
  src/pgos/scan_context.cpp
  src/pgos/session_aligner.cpp
)
target_include_directories(pgos PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${EIGEN3_INCLUDE_DIR}
  ${PCL_INCLUDE_DIRS})
# small_gicp::small_gicp carries OpenMP; without it its pragmas are silently
# ignored and it runs single-threaded.
target_link_libraries(pgos PUBLIC
  ${PCL_LIBRARIES}
  gtsam
  small_gicp::small_gicp
  map_sessions
)
# The localizer's last pose file (last_pose_file).
target_link_libraries(pgos PRIVATE nlohmann_json::nlohmann_json)

# The two parts of pgo_node that need no ROS, each a library so its unit test
# links it: the "map so far" hand-off's files and notice (PCL and JSON), and
# the clean_map processes the node starts (POSIX only).
add_library(map_cloud_handoff STATIC src/map_cloud_handoff.cpp)
target_include_directories(map_cloud_handoff PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${EIGEN3_INCLUDE_DIR}
  ${PCL_INCLUDE_DIRS})
target_link_libraries(map_cloud_handoff
  PUBLIC ${PCL_LIBRARIES}
  PRIVATE nlohmann_json::nlohmann_json)

add_library(map_clean_launcher STATIC src/map_clean_launcher.cpp)
target_include_directories(map_clean_launcher PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

add_executable(pgo_node
  src/apps/pgo_node.cpp
  src/pgo_node_impl.cpp
)
ament_target_dependencies(pgo_node ${SYNCAI_MAPPING_DEPS} ament_index_cpp)
target_link_libraries(pgo_node
  pgos
  dynamic_removal_recipe
  map_cloud_handoff
  map_clean_launcher
)

install(TARGETS pgo_node clean_map apply_octomap_edits
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch params
  DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # pgos/ is upstream code without per-file licence headers (LICENSE covers
  # it); copyright and cpplint are off as upstream had them.
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  # .clang-format (checked in CI) and uncrustify's ROS style contradict each other.
  set(ament_cmake_uncrustify_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_scan_context test/test_scan_context.cpp)
  target_link_libraries(test_scan_context pgos)
  # Loop closure end to end on a synthetic building. Slow-ish.
  ament_add_gtest(test_loop_closure test/test_loop_closure.cpp TIMEOUT 300)
  target_link_libraries(test_loop_closure pgos)
  ament_add_gtest(test_map_writer test/test_map_writer.cpp)
  target_link_libraries(test_map_writer pgos)
  ament_add_gtest(test_last_pose_file test/test_last_pose_file.cpp)
  target_link_libraries(test_last_pose_file pgos)
  ament_add_gtest(test_map_reader test/test_map_reader.cpp)
  target_link_libraries(test_map_reader pgos)
  # A resumed run on the same synthetic building: the saved map held fixed, the
  # new run tied to it. Slow-ish.
  ament_add_gtest(test_resume_mapping test/test_resume_mapping.cpp TIMEOUT 300)
  target_link_libraries(test_resume_mapping pgos)
  ament_add_gtest(test_session_aligner test/test_session_aligner.cpp TIMEOUT 300)
  target_link_libraries(test_session_aligner pgos)
  ament_add_gtest(test_octomap_edits test/test_octomap_edits.cpp)
  target_link_libraries(test_octomap_edits dynamic_removal_edits)
  # The cleaner on generated save directories: what changed between the runs of
  # a resumed map.
  ament_add_gtest(test_map_clean test/test_map_clean.cpp TIMEOUT 300)
  target_link_libraries(test_map_clean dynamic_removal)
  ament_add_gtest(test_map_cloud_handoff test/test_map_cloud_handoff.cpp)
  target_link_libraries(test_map_cloud_handoff map_cloud_handoff nlohmann_json::nlohmann_json)
  # Spawns /bin/sh children and reaps them.
  ament_add_gtest(test_map_clean_launcher test/test_map_clean_launcher.cpp)
  target_link_libraries(test_map_clean_launcher map_clean_launcher)
  # images.json, and which camera frame a keyframe takes.
  ament_add_gtest(test_keyframe_images test/test_keyframe_images.cpp)
  target_link_libraries(test_keyframe_images map_sessions)
  # The camera models clean_map colours the map through.
  ament_add_gtest(test_colorize test/test_colorize.cpp)
  target_link_libraries(test_colorize dynamic_removal)
  ament_add_gtest(test_recipe test/test_recipe.cpp)
  target_link_libraries(test_recipe dynamic_removal_recipe nlohmann_json::nlohmann_json)
endif()

ament_package()
