cmake_minimum_required(VERSION 3.5)
project(sick_scan_api_client)

# Use C++17 for std::filesystem support
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -pthread")
set(PCL_DIR "/usr/lib/cmake/pcl")

# Add 'surface' to the required PCL components
find_package(PCL 1.10 REQUIRED COMPONENTS common io visualization segmentation people surface)

include_directories(${PCL_INCLUDE_DIRS})
add_definitions(${PCL_DEFINITIONS})

find_library(SICK_SCAN_XD_LIB
    NAMES sick_scan_xd_shared_lib
    PATHS /home/sukesh/Downloads/workspace/sick_scan_ws/build
    NO_DEFAULT_PATH
    REQUIRED
)

set(SICK_SCAN_XD_ROOT_DIR "/home/sukesh/Downloads/workspace/sick_scan_ws/sick_scan_xd/include")

set(SOURCES
    src/sick_scan_api_client.cpp
    src/sick_scan_xd_api_wrapper.c
    src/nmea_logger.cpp
)

set(HEADERS
    include/sick_scan_api_client.h
    include/nmea_logger.h
)

set(LIBRARIES
    ${SICK_SCAN_XD_LIB}
    ${PCL_LIBRARIES}
)

add_library(${PROJECT_NAME} ${SOURCES} ${HEADERS})

target_include_directories(${PROJECT_NAME} PUBLIC
    "${SICK_SCAN_XD_ROOT_DIR}"
    ${PROJECT_SOURCE_DIR}/include
)

# Link stdc++fs for GCC < 9 if needed (safe to add for portability)
target_link_libraries(${PROJECT_NAME} PUBLIC dl ${LIBRARIES} stdc++fs)

add_executable(${PROJECT_NAME}_ex ${SOURCES} src/main.cpp)

target_include_directories(${PROJECT_NAME}_ex PUBLIC
    "${SICK_SCAN_XD_ROOT_DIR}"
    ${PROJECT_SOURCE_DIR}/include
)

target_link_libraries(${PROJECT_NAME}_ex PUBLIC dl ${LIBRARIES} stdc++fs)

message(STATUS "Using sick_scan_xd shared library at: ${SICK_SCAN_XD_LIB}")