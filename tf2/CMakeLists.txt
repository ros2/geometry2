cmake_minimum_required(VERSION 3.20)
project(tf2)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -Wnon-virtual-dtor -Woverloaded-virtual)
endif()

find_package(ament_cmake_ros REQUIRED)
find_package(ament_cmake_ros_core REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rcutils REQUIRED)
find_package(rosidl_runtime_cpp REQUIRED)

# export user definitions

#CPP Libraries
add_library(tf2
  src/cache.cpp
  src/buffer_core.cpp
  src/convert.cpp
  src/exceptions.cpp
  src/static_cache.cpp
  src/time.cpp
  src/utils.cpp)
target_include_directories(tf2 PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>")
target_link_libraries(tf2 PUBLIC
  geometry_msgs::geometry_msgs)
target_link_libraries(tf2 PRIVATE
  ament_cmake_ros_core::ament_ros_defaults
  builtin_interfaces::builtin_interfaces
  rcutils::rcutils)

# Causes the visibility macros to use dllexport rather than dllimport,
# which is appropriate when building the dll but not consuming it.
target_compile_definitions(tf2 PRIVATE "TF2_BUILDING_DLL")

install(TARGETS tf2 EXPORT export_tf2
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})

# Tests
if(BUILD_TESTING)
  find_package(ament_cmake_google_benchmark REQUIRED)
  find_package(ament_cmake_copyright REQUIRED)
  find_package(ament_cmake_cpplint REQUIRED)
  find_package(ament_cmake_lint_cmake REQUIRED)
  find_package(ament_cmake_uncrustify REQUIRED)
  find_package(ament_cmake_xmllint REQUIRED)

  # Should not lint external code
  set(
    _linter_excludes
    include/tf2/LinearMath/Matrix3x3.h
    include/tf2/LinearMath/MinMax.h
    include/tf2/LinearMath/QuadWord.h
    include/tf2/LinearMath/Quaternion.h
    include/tf2/LinearMath/Scalar.h
    include/tf2/LinearMath/Transform.h
    include/tf2/LinearMath/Vector3.h
    include/tf2/LinearMath/Matrix3x3.hpp
    include/tf2/LinearMath/MinMax.hpp
    include/tf2/LinearMath/QuadWord.hpp
    include/tf2/LinearMath/Quaternion.hpp
    include/tf2/LinearMath/Scalar.hpp
    include/tf2/LinearMath/Transform.hpp
    include/tf2/LinearMath/Vector3.hpp
  )

  ament_copyright(EXCLUDE ${_linter_excludes})
  ament_cpplint(EXCLUDE ${_linter_excludes})
  ament_lint_cmake()
  ament_uncrustify(
    EXCLUDE ${_linter_excludes}
    LANGUAGE c++
  )
  ament_xmllint()

  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_cache_unittest test/cache_unittest.cpp)
  if(TARGET test_cache_unittest)
    target_link_libraries(test_cache_unittest
      ament_cmake_ros_core::ament_ros_defaults tf2)
  endif()

  ament_add_google_benchmark(cache_benchmark test/cache_benchmark.cpp)
  if(TARGET cache_benchmark)
    target_link_libraries(cache_benchmark
      ament_cmake_ros_core::ament_ros_defaults tf2)
  endif()

  ament_add_gtest(test_static_cache_unittest test/static_cache_test.cpp)
  if(TARGET test_static_cache_unittest)
    target_link_libraries(test_static_cache_unittest
      ament_cmake_ros_core::ament_ros_defaults tf2)
  endif()

  ament_add_gtest(test_simple_tf2_core test/simple_tf2_core.cpp)
  if(TARGET test_simple_tf2_core)
    target_link_libraries(test_simple_tf2_core
      ament_cmake_ros_core::ament_ros_defaults
      builtin_interfaces::builtin_interfaces
      tf2
      # Used, but not linked to test tf2's exports:
      #   geometry_msgs::geometry_msgs
    )
  endif()

  ament_add_gtest(test_time test/test_time.cpp)
  if(TARGET test_time)
    target_link_libraries(test_time
      ament_cmake_ros_core::ament_ros_defaults tf2)
  endif()

  ament_add_gtest(test_storage test/test_storage.cpp)
  if(TARGET test_storage)
    target_link_libraries(test_storage
      ament_cmake_ros_core::ament_ros_defaults tf2)
  endif()

  # getTimestamp() and getFrameId() without a specialization must be a compile error,
  # so this test builds a file that has to fail and checks the error message.
  add_executable(test_convert_missing_specialization EXCLUDE_FROM_ALL
    test/test_convert_missing_specialization.cpp)
  target_link_libraries(test_convert_missing_specialization tf2)
  add_test(
    NAME test_convert_missing_specialization
    COMMAND ${CMAKE_COMMAND} --build ${CMAKE_BINARY_DIR}
      --target test_convert_missing_specialization)
  set_tests_properties(test_convert_missing_specialization PROPERTIES
    PASS_REGULAR_EXPRESSION "getTimestamp\\(\\) is not specialized for this type")
endif()

ament_export_dependencies(geometry_msgs rosidl_runtime_cpp)

# Export modern CMake targets
ament_export_targets(export_tf2)

ament_package()
