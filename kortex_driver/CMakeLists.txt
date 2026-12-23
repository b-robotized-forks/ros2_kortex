cmake_minimum_required(VERSION 3.14)
include(FetchContent)

project(kortex_driver)

# Timestamp extracted archives at extraction time so a URL change forces a rebuild.
if(POLICY CMP0135)
  cmake_policy(SET CMP0135 NEW)
endif()

# Default to C++17
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra)
endif()

# this is needed by the kortex_api to tell it we are compiling for linux
add_definitions(-D_OS_UNIX=1)

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(kortex_api REQUIRED)
find_package(realtime_tools REQUIRED)

# Kortex API version: the archive URLs and the firmware check in on_configure use it
set(KORTEX_API_VERSION_MAJOR 2)
set(KORTEX_API_VERSION_MINOR 8)
set(KORTEX_API_VERSION_PATCH 0)
set(KORTEX_API_VERSION
  "${KORTEX_API_VERSION_MAJOR}.${KORTEX_API_VERSION_MINOR}.${KORTEX_API_VERSION_PATCH}")

#Current: only support Linux x86_64 and aarch64
if(CMAKE_SYSTEM_NAME STREQUAL "Linux" AND CMAKE_SYSTEM_PROCESSOR STREQUAL "aarch64")
  FetchContent_Declare(
    kinova_binary_api
    URL https://artifactory.kinovaapps.com:443/artifactory/generic-public/kortex/API/${KORTEX_API_VERSION}/linux_aarch64_gcc_7.4.zip
    URL_HASH SHA256=b16b184424724486664f4430fd6e43a8da703ed4b46dfdb25f5e36b8ac4732ae
  )
elseif(CMAKE_SYSTEM_NAME STREQUAL "Linux" AND CMAKE_SYSTEM_PROCESSOR STREQUAL "x86_64")
  FetchContent_Declare(
    kinova_binary_api
    URL https://artifactory.kinovaapps.com:443/artifactory/generic-public/kortex/API/${KORTEX_API_VERSION}/linux_x86-64_gcc_5.4.zip
    URL_HASH SHA256=3c5cbb273b366c5b7cc277abed29574b38b4d2c2ce02877178290adbb76d7c3c
  )
else()
  # TODO(future) to support ARM or other builds logic could go here to fetch the precompiled libKortexApiCpp.a
  # see notes in kortex_api CMakeList.txt
  message(WARNING "Detected ${CMAKE_SYSTEM_NAME} and ${CMAKE_SYSTEM_PROCESSOR}")
  message(FATAL_ERROR "Unsupported System: currently support is for Linux x68_64 or aarch64.")
endif()

FetchContent_MakeAvailable(kinova_binary_api)

# CMake does not allow IMPORTED libraries to be installed
# The package kortex_api will download and setup the include directories
add_library(KortexApiCpp STATIC IMPORTED)
set_target_properties(KortexApiCpp PROPERTIES
  IMPORTED_LOCATION ${kinova_binary_api_SOURCE_DIR}/lib/release/libKortexApiCpp.a
  INTERFACE_LINK_LIBRARIES KortexApiCpp
)
target_link_libraries(KortexApiCpp INTERFACE pthread)
add_dependencies(KortexApiCpp kortex_api)

## COMPILE
add_library(
  ${PROJECT_NAME}
  SHARED
  src/cycle_statistics.cpp
  src/hardware_interface.cpp
  src/kortex_math_util.cpp
)
target_link_libraries(${PROJECT_NAME} KortexApiCpp realtime_tools::thread_priority)
target_include_directories(
  ${PROJECT_NAME}
  PRIVATE
  include
)
# The version.h of the Kortex API has a generic name and include guard: do not include it
target_compile_definitions(
  ${PROJECT_NAME}
  PRIVATE
  KORTEX_API_VERSION="${KORTEX_API_VERSION}"
  KORTEX_API_VERSION_MAJOR=${KORTEX_API_VERSION_MAJOR}
  KORTEX_API_VERSION_MINOR=${KORTEX_API_VERSION_MINOR}
)
# kortex_api is the headers for the Kortex API
target_include_directories(${PROJECT_NAME} SYSTEM PRIVATE ${kortex_api_INCLUDE_DIRS})
target_link_libraries(
  ${PROJECT_NAME}
  hardware_interface::hardware_interface
  pluginlib::pluginlib
  rclcpp::rclcpp
)

pluginlib_export_plugin_description_file(hardware_interface hardware_interface_plugin.xml)

# INSTALL
install(
  TARGETS ${PROJECT_NAME}
  DESTINATION lib
)
install(
  DIRECTORY include/
  DESTINATION include
)

if(BUILD_TESTING)
  find_package(ament_cmake_gmock REQUIRED)
  ament_add_gmock(test_cycle_statistics test/test_cycle_statistics.cpp src/cycle_statistics.cpp)
  target_include_directories(test_cycle_statistics PRIVATE include)
endif()

## EXPORTS
ament_export_include_directories(
  include
)
ament_export_libraries(
  ${PROJECT_NAME}
)
ament_export_dependencies(
  hardware_interface
  kortex_api
  pluginlib
  rclcpp
)
ament_package()
