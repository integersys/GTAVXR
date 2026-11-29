cmake_minimum_required(VERSION 3.20)
project(gtavxr_bridge_hand_tests LANGUAGES CXX)

enable_testing()

add_executable(gtavxr_hand_tracking_tests hand_tracking_tests.cpp)
target_compile_features(gtavxr_hand_tracking_tests PRIVATE cxx_std_20)
if(MSVC)
    target_compile_options(gtavxr_hand_tracking_tests PRIVATE /utf-8 /W4 /EHsc)
else()
    target_compile_options(gtavxr_hand_tracking_tests PRIVATE -Wall -Wextra -Wpedantic)
endif()

add_test(NAME gtavxr_hand_tracking_tests COMMAND gtavxr_hand_tracking_tests)

