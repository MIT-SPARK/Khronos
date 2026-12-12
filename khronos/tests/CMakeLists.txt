find_package(GTest REQUIRED)

include(GoogleTest)
enable_testing()

add_executable(
  test_${PROJECT_NAME}
  main.cpp
  test_spatio_temporal_map.cpp
  active_window/tracking/test_max_iou_tracker.cpp
  active_window/tracking/test_external_tracker.cpp
  active_window/data/test_accumulated_shape.cpp
  active_window/data/test_frame_data_buffer.cpp
  active_window/integration/test_tracking_integrator.cpp
  active_window/object_extraction/test_accumulated_object_extractor.cpp
  active_window/object_extraction/test_mesh_object_extractor.cpp
  active_window/test_track_logger.cpp
  active_window/object_extraction/test_dynamic_trajectory_extractor.cpp
  active_window/object_extraction/test_object_worker_pool.cpp
  active_window/object_detection/test_instance_forwarding.cpp)
target_link_libraries(test_${PROJECT_NAME} ${PROJECT_NAME} GTest::gtest_main)
gtest_add_tests(TARGET test_${PROJECT_NAME})
