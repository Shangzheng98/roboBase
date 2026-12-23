cmake_minimum_required(VERSION 3.13)
project(RoboBaseStudio VERSION 3.0.0 LANGUAGES CXX)
include(CTest)
find_package(OpenCV 4 REQUIRED COMPONENTS core imgproc imgcodecs videoio dnn)

# This target is intentionally independent of RobotBase, the camera SDK and serial port.
add_executable(roboBase3 main.cpp report.cpp
    legacy/armor.cpp legacy/legacy.cpp demo/scene.cpp ai/model.cpp import/yolo.cpp)
target_compile_features(roboBase3 PRIVATE cxx_std_17)
target_include_directories(roboBase3 PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}")
target_include_directories(roboBase3 SYSTEM PRIVATE ${OpenCV_INCLUDE_DIRS})
target_link_libraries(roboBase3 PRIVATE ${OpenCV_LIBS})
if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU" AND CMAKE_CXX_COMPILER_VERSION VERSION_LESS 9)
    target_link_libraries(roboBase3 PRIVATE stdc++fs)
endif()
target_compile_definitions(roboBase3 PRIVATE STUDIO_ASSETS="${CMAKE_CURRENT_SOURCE_DIR}")

if(BUILD_TESTING)
    find_package(Python3 COMPONENTS Interpreter REQUIRED)
    add_test(NAME comparison COMMAND ${Python3_EXECUTABLE}
             "${CMAKE_CURRENT_SOURCE_DIR}/tests/compare.py" $<TARGET_FILE:roboBase3>)
    set_tests_properties(comparison PROPERTIES TIMEOUT 90)
endif()
