cmake_minimum_required(VERSION 3.20)
project(dart_host_tests C)

enable_testing()
add_executable(dart_sm_goal_test
    dart_sm_goal_test.c
    ../application/A_Dart/dart_sm.c
    ../application/A_Dart/loader/detached_reload_strategy.c
)
target_compile_features(dart_sm_goal_test PRIVATE c_std_11)
target_include_directories(dart_sm_goal_test PRIVATE
    ../application/A_Dart
    ../application/A_Dart/loader
    ../application/framework
)
if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(dart_sm_goal_test PRIVATE -Wall -Wextra -Werror)
endif()
if(UNIX)
    target_link_libraries(dart_sm_goal_test PRIVATE m)
endif()
add_test(NAME dart_sm_goal_test COMMAND dart_sm_goal_test)
