cmake_minimum_required(VERSION 3.10)
project(RobotBase LANGUAGES CXX)

include(CTest)
find_package(Threads REQUIRED)
find_path(BOOST_INCLUDE_DIR boost/circular_buffer.hpp)
if(NOT BOOST_INCLUDE_DIR)
    message(FATAL_ERROR "Install the Boost headers (libboost-dev).")
endif()

option(ROBOBASE_GUI "Enable the original OpenCV debug windows" OFF)
set(cv_components core imgproc calib3d)
if(ROBOBASE_GUI)
    list(APPEND cv_components highgui)
endif()
find_package(OpenCV 4.1 REQUIRED COMPONENTS ${cv_components})

# Some Galaxy SDK distributions export DxRaw8toRGB24 from gxiapi itself.
find_library(GXIAPI_LIBRARY NAMES gxiapi)
find_library(DXIMAGEPROC_LIBRARY NAMES dximageproc DxImageProc)
set(daheng_default OFF)
if(GXIAPI_LIBRARY)
    set(daheng_default ON)
endif()
option(ROBOBASE_WITH_DAHENG "Link RobotBase to the installed Galaxy SDK" ${daheng_default})
if(ROBOBASE_WITH_DAHENG AND NOT GXIAPI_LIBRARY)
    message(FATAL_ERROR "Set GXIAPI_LIBRARY to libgxiapi.so or configure with -DROBOBASE_WITH_DAHENG=OFF")
endif()

add_library(robobase_core STATIC
    RobotBase/Calibration.cpp
    RobotBase/Robogrinder_SDK/serial_port.cpp
    RobotBase/ThreadManagement/Thread_management.cpp
    RobotBase/vision/autoAim/armor.cpp
    RobotBase/vision/autoAim/autoAim.cpp
    RobotBase/vision/bigbuff/BigbuffDetection.cpp
    RobotBase/vision/bigbuff/pred_algrsm.cpp
    RobotBase/vision/cam/Daheng.cpp)
target_compile_features(robobase_core PUBLIC cxx_std_17)
target_include_directories(robobase_core PUBLIC RobotBase)
target_include_directories(robobase_core SYSTEM PUBLIC ${BOOST_INCLUDE_DIR} ${OpenCV_INCLUDE_DIRS})
target_link_libraries(robobase_core PUBLIC Threads::Threads ${OpenCV_LIBS})
target_compile_definitions(robobase_core PUBLIC ROBOBASE_GUI=$<BOOL:${ROBOBASE_GUI}>)

add_executable(RobotBase RobotBase/main.cpp)
target_link_libraries(RobotBase PRIVATE robobase_core)
if(ROBOBASE_WITH_DAHENG)
    target_compile_definitions(RobotBase PRIVATE ROBOBASE_HARDWARE)
    target_link_libraries(RobotBase PRIVATE ${GXIAPI_LIBRARY})
    if(DXIMAGEPROC_LIBRARY)
        target_link_libraries(RobotBase PRIVATE ${DXIMAGEPROC_LIBRARY})
    endif()
else()
    message(STATUS "RobotBase offline build (no Galaxy SDK). Run RobotBase --check.")
endif()

if(BUILD_TESTING)
    add_executable(camera_test tests/camera_test.cpp tests/fake_camera.cpp)
    add_executable(serial_test tests/serial_test.cpp)
    add_executable(queue_test tests/queue_test.cpp)
    foreach(test IN ITEMS camera_test serial_test queue_test)
        target_link_libraries(${test} PRIVATE robobase_core)
        add_test(NAME ${test} COMMAND ${test})
        set_tests_properties(${test} PROPERTIES TIMEOUT 10)
    endforeach()

    add_test(NAME config_check COMMAND RobotBase --check ${CMAKE_CURRENT_SOURCE_DIR}/config.json)
    if(NOT ROBOBASE_GUI)
        # Exercise the real app entry point without linking or opening any hardware.
        find_program(PYTHON_EXECUTABLE NAMES python3)
        if(NOT PYTHON_EXECUTABLE)
            message(FATAL_ERROR "Install Python 3 for the lifecycle test or set BUILD_TESTING=OFF")
        endif()
        add_executable(runtime_test_app RobotBase/main.cpp tests/fake_camera.cpp)
        target_compile_definitions(runtime_test_app PRIVATE ROBOBASE_HARDWARE)
        target_link_libraries(runtime_test_app PRIVATE robobase_core)
        add_test(NAME lifecycle COMMAND ${PYTHON_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tests/lifecycle.py
                 $<TARGET_FILE:runtime_test_app> ${CMAKE_CURRENT_SOURCE_DIR}/config.json)
        set_tests_properties(lifecycle PROPERTIES TIMEOUT 15)
    endif()
endif()
