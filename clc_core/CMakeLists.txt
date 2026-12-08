add_library(clc_core SHARED
  src/eigen_adapters.cpp
  src/pcd_io.cpp
  src/session.cpp
  src/calibration_service.cpp
  src/automatic_alignment.cpp
  src/fusion_service.cpp
  src/camera_intrinsics_io.cpp
  src/scan_geometry.cpp
  src/dataset_util.cpp
  src/colormap.cpp
  src/range_image.cpp
  src/point_color_model.cpp
  src/nid_cloud_prep.cpp
)
target_include_directories(clc_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
if(TARGET direct_visual_lidar_calibration::vlcal_align)
  set(_clc_vlcal_target direct_visual_lidar_calibration::vlcal_align)
else()
  set(_clc_vlcal_target vlcal_align)
endif()
if(TARGET direct_visual_lidar_calibration::vlcal_preprocess)
  set(_clc_preprocess_target direct_visual_lidar_calibration::vlcal_preprocess)
else()
  set(_clc_preprocess_target vlcal_preprocess)
endif()
if(TARGET glim::glim_cloud_fusion)
  set(_clc_fusion_target glim::glim_cloud_fusion)
elseif(TARGET glim::cloud_fusion)
  set(_clc_fusion_target glim::cloud_fusion)
else()
  set(_clc_fusion_target glim_cloud_fusion)
endif()
if(TARGET PCL::io)
  set(_clc_pcl_target PCL::io)
else()
  set(_clc_pcl_target ${PCL_IO_LIBRARIES})
endif()
target_link_libraries(clc_core PUBLIC
  clc_linalg
  ${_clc_vlcal_target}
  ${_clc_fusion_target}
  ${_clc_pcl_target}
  opencv_core
  opencv_imgproc
  opencv_imgcodecs
)
target_link_libraries(clc_core PRIVATE Eigen3::Eigen yaml-cpp::yaml-cpp)
if(PCL_INCLUDE_DIRS)
  target_include_directories(clc_core SYSTEM PUBLIC ${PCL_INCLUDE_DIRS})
endif()

option(BUILD_CLC_CORE_TESTS "Build clc_core unit tests" ON)
if(BUILD_CLC_CORE_TESTS)
  add_executable(clc_core_tests tests/clc_core_tests.cpp)
  target_link_libraries(clc_core_tests PRIVATE clc_core yaml-cpp::yaml-cpp)
  add_test(NAME clc_core_tests COMMAND clc_core_tests)
endif()

if(BUILD_CLC_CORE_TESTS AND BUILD_CLC_AUTO_INITIAL_ALIGNMENT)
  add_executable(automatic_alignment_tests tests/automatic_alignment_tests.cpp)
  target_link_libraries(automatic_alignment_tests PRIVATE clc_core)
  add_test(NAME automatic_alignment_tests COMMAND automatic_alignment_tests)
endif()
if(BUILD_CLC_CORE_TESTS AND BUILD_CLC_AUTO_INITIAL_ALIGNMENT)
  add_executable(full_pose_ransac_tests tests/full_pose_ransac_tests.cpp)
  target_link_libraries(full_pose_ransac_tests PRIVATE clc_core)
  add_test(NAME full_pose_ransac_tests COMMAND full_pose_ransac_tests)
endif()

if(BUILD_CLC_AUTO_INITIAL_ALIGNMENT)
  find_package(opengv CONFIG REQUIRED)
  find_package(onnxruntime 1.32 CONFIG REQUIRED)
  find_package(OpenSSL REQUIRED)
  find_package(Ceres REQUIRED)
  target_sources(clc_core PRIVATE src/full_pose_ransac.cpp src/onnx_feature_matcher.cpp src/intensity_projection.cpp)
  target_compile_definitions(clc_core PRIVATE CLC_AUTO_INITIAL_ALIGNMENT)
  target_link_libraries(clc_core PRIVATE opengv Ceres::ceres onnxruntime::onnxruntime OpenSSL::Crypto ${_clc_preprocess_target})
endif()
if(BUILD_CLC_CORE_TESTS)
  add_executable(automatic_alignment_api_tests tests/automatic_alignment_api_tests.cpp)
  target_link_libraries(automatic_alignment_api_tests PRIVATE clc_core)
  add_test(NAME automatic_alignment_api_tests COMMAND automatic_alignment_api_tests)
endif()
if(BUILD_CLC_AUTO_INITIAL_ALIGNMENT AND BUILD_CLC_CORE_TESTS)
  add_executable(automatic_alignment_session_smoke tests/automatic_alignment_session_smoke.cpp)
  target_link_libraries(automatic_alignment_session_smoke PRIVATE clc_core)
endif()
if(BUILD_CLC_AUTO_INITIAL_ALIGNMENT AND BUILD_CLC_CORE_TESTS)
  add_executable(unique_inliers_tests tests/unique_inliers_tests.cpp)
  add_test(NAME unique_inliers_tests COMMAND unique_inliers_tests)
endif()
if(BUILD_CLC_AUTO_INITIAL_ALIGNMENT AND BUILD_CLC_CORE_TESTS)
  add_executable(matching_views_tests tests/matching_views_tests.cpp)
  target_link_libraries(matching_views_tests PRIVATE Eigen3::Eigen)
  add_test(NAME matching_views_tests COMMAND matching_views_tests)
endif()
