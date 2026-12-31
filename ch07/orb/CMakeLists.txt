cmake_minimum_required(VERSION 3.14)
project(OrbMatching LANGUAGES CXX)

find_package(OpenCV REQUIRED COMPONENTS core features2d imgcodecs imgproc)
add_executable(orb_match orb_match.cpp)
target_compile_features(orb_match PRIVATE cxx_std_17)
target_include_directories(orb_match PRIVATE ${OpenCV_INCLUDE_DIRS})
target_link_libraries(orb_match PRIVATE ${OpenCV_LIBS})

include(CTest)
if(BUILD_TESTING)
    add_test(NAME orb_translation COMMAND orb_match --demo demo)
    # 纯色图没有关键点，不能对空匹配列表求最小距离。
    string(REPEAT "0 " 16384 pixels)
    set(blank "${CMAKE_CURRENT_BINARY_DIR}/blank.pgm")
    file(WRITE "${blank}" "P2\n128 128\n255\n${pixels}\n")
    add_test(NAME orb_blank COMMAND orb_match "${blank}" "${blank}")
    set_tests_properties(orb_blank PROPERTIES PASS_REGULAR_EXPRESSION "No ORB descriptors")
endif()
