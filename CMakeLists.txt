cmake_minimum_required(VERSION 3.16)
project(aemot_realtime CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Default to an optimized build unless the caller asked for something else.
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

# --- Dependencies ---------------------------------------------------------

find_package(OpenCV REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(Threads REQUIRED)
find_package(yaml-cpp REQUIRED)

find_package(PkgConfig REQUIRED)
pkg_check_modules(LIBUSB REQUIRED IMPORTED_TARGET libusb-1.0)

# --- Metavision SDK (Prophesee) -------------------------------------------

# core   : algorithms, utilities
# stream : Camera, event streaming (required for file and live camera)
# ui     : optional, for visualisation windows (can be added later)
find_package(MetavisionSDK REQUIRED COMPONENTS core stream)

# --- Executables ----------------------------------------------------------

# Shared processing code
set(PROCESSING_SOURCES
    src/processing.cpp
    src/config.cpp
    # src/frequency_estimator.cpp
)

# evk3_decode: file or live-camera driver + shared processing
add_executable(evk3_decode
    src/file_driver.cpp
    src/config.cpp
    # src/frequency_estimator.cpp
    ${PROCESSING_SOURCES}
)

target_include_directories(evk3_decode PRIVATE
    ${CMAKE_SOURCE_DIR}
)

target_link_libraries(evk3_decode PRIVATE
    ${OpenCV_LIBS}
    Eigen3::Eigen
    Threads::Threads
    MetavisionSDK::core
    MetavisionSDK::stream
    yaml-cpp::yaml-cpp
    # PkgConfig::LIBUSB  # only if you still need it somewhere
)

# Optional: future live-camera target (same structure, different driver)
# add_executable(aemot_realtime
#     src/camera_driver.cpp
#     ${PROCESSING_SOURCES}
# )
#
# target_include_directories(aemot_realtime PRIVATE
#     ${CMAKE_SOURCE_DIR}
# )
#
# target_link_libraries(aemot_realtime PRIVATE
#     ${OpenCV_LIBS}
#     Eigen3::Eigen
#     yaml-cpp::yaml-cpp
#     Threads::Threads
#     MetavisionSDK::core
#     MetavisionSDK::stream
#     PkgConfig::LIBUSB
# )