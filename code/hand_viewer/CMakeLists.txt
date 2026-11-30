cmake_minimum_required(VERSION 3.20)
project(gtavxr_hand_viewer LANGUAGES CXX)

find_package(Threads REQUIRED)

enable_testing()
add_executable(gtavxr_hand_viewer_simulator_tests tests/simulator_tests.cpp)
target_compile_features(gtavxr_hand_viewer_simulator_tests PRIVATE cxx_std_20)
if(MSVC)
    target_compile_options(gtavxr_hand_viewer_simulator_tests PRIVATE /utf-8 /W4 /EHsc)
else()
    target_compile_options(gtavxr_hand_viewer_simulator_tests PRIVATE -Wall -Wextra -Wpedantic)
endif()
add_test(NAME gtavxr_hand_viewer_simulator_tests COMMAND gtavxr_hand_viewer_simulator_tests)
