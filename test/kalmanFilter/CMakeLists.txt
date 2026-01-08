include(FetchContent)

FetchContent_Declare(
  googletest
  GIT_REPOSITORY https://github.com/google/googletest.git
  GIT_TAG v1.14.0
)

if (MSVC)
  set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
endif()
FetchContent_MakeAvailable(googletest)

add_executable(
  kalmanFilter_test
  kalmanFilter_test.cpp
  ../../src/StallWarningSystem/src/kalmanFilter/KalmanFilter.cpp
  ../../src/StallWarningSystem/src/linAlg/Matrix.cpp
  ../../src/StallWarningSystem/src/linAlg/Vector.cpp
)

target_include_directories(
  kalmanFilter_test
  PRIVATE
    ../../src/StallWarningSystem/src/kalmanFilter
    ../../src/StallWarningSystem/src/linAlg
    ${gtest_SOURCE_DIR}/include
)

target_link_libraries(
  kalmanFilter_test
  PRIVATE
    GTest::gtest_main
)

include(GoogleTest)
gtest_discover_tests(kalmanFilter_test)
