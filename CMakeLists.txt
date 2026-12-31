cmake_minimum_required(VERSION 3.14)
project(SlamNewton LANGUAGES CXX)

find_package(Eigen3 3.3 REQUIRED NO_MODULE)
add_executable(slam_newton Newton_slam/slam_newton.cpp)
target_compile_features(slam_newton PRIVATE cxx_std_11)
target_link_libraries(slam_newton PRIVATE Eigen3::Eigen)

include(CTest)
if(BUILD_TESTING)
    add_test(NAME noisy_fit COMMAND slam_newton)
    add_test(NAME recover_parameters COMMAND slam_newton --no-noise)
endif()
