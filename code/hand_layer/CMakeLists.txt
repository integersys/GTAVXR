cmake_minimum_required(VERSION 3.20)
project(gtavxr_hand_layer LANGUAGES CXX)

find_path(OPENXR_INCLUDE_DIR NAMES openxr/openxr_loader_negotiation.h REQUIRED)

add_library(gtavxr_hand_layer SHARED layer.cpp)
set_target_properties(gtavxr_hand_layer PROPERTIES PREFIX "")
target_compile_features(gtavxr_hand_layer PRIVATE cxx_std_20)
target_compile_definitions(gtavxr_hand_layer PRIVATE WIN32_LEAN_AND_MEAN NOMINMAX)
target_include_directories(gtavxr_hand_layer PRIVATE "${OPENXR_INCLUDE_DIR}")
if(MSVC)
    target_compile_options(gtavxr_hand_layer PRIVATE /utf-8 /W4 /EHsc)
endif()

add_custom_command(TARGET gtavxr_hand_layer POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy_if_different "${CMAKE_CURRENT_SOURCE_DIR}/gtavxr_hand_layer.json" "$<TARGET_FILE_DIR:gtavxr_hand_layer>"
    COMMAND ${CMAKE_COMMAND} -E copy_if_different "${CMAKE_CURRENT_SOURCE_DIR}/register_layer.ps1" "$<TARGET_FILE_DIR:gtavxr_hand_layer>"
    COMMAND ${CMAKE_COMMAND} -E copy_if_different "${CMAKE_CURRENT_SOURCE_DIR}/../bridge/hand-tracking.ini" "$<TARGET_FILE_DIR:gtavxr_hand_layer>")

enable_testing()
add_executable(gtavxr_hand_layer_tests tests/layer_tests.cpp)
target_compile_features(gtavxr_hand_layer_tests PRIVATE cxx_std_20)
target_compile_definitions(gtavxr_hand_layer_tests PRIVATE WIN32_LEAN_AND_MEAN NOMINMAX)
target_include_directories(gtavxr_hand_layer_tests PRIVATE "${OPENXR_INCLUDE_DIR}")
if(MSVC)
    target_compile_options(gtavxr_hand_layer_tests PRIVATE /utf-8 /W4 /EHsc)
endif()
add_dependencies(gtavxr_hand_layer_tests gtavxr_hand_layer)
add_test(NAME gtavxr_hand_layer_tests COMMAND gtavxr_hand_layer_tests WORKING_DIRECTORY "$<TARGET_FILE_DIR:gtavxr_hand_layer>")
