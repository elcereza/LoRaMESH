cmake_minimum_required(VERSION 3.16)

# ESP-IDF component mode (registered by the ESP-IDF build system).
if(COMMAND idf_component_register)
    idf_component_register(SRCS "src/core/LoRaMESH.cpp"
                           INCLUDE_DIRS "src"
                           REQUIRES driver esp_timer)
    return()
endif()

project(LoRaMESH VERSION 1.0.3 LANGUAGES CXX)
include(GNUInstallDirs)
include(CMakePackageConfigHelpers)

add_library(loramesh STATIC src/core/LoRaMESH.cpp)
add_library(LoRaMESH::loramesh ALIAS loramesh)
target_compile_features(loramesh PUBLIC cxx_std_11)
target_include_directories(loramesh PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/src>
    $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}/loramesh>)
if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
    target_sources(loramesh PRIVATE src/adapters/linux/LinuxSerialTransport.cpp)
endif()

install(TARGETS loramesh EXPORT LoRaMESHTargets
        ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR})
install(DIRECTORY src/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/loramesh
        FILES_MATCHING PATTERN "*.h")
install(EXPORT LoRaMESHTargets NAMESPACE LoRaMESH::
        DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/LoRaMESH)
configure_package_config_file(cmake/LoRaMESHConfig.cmake.in
    "${CMAKE_CURRENT_BINARY_DIR}/LoRaMESHConfig.cmake"
    INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/LoRaMESH)
write_basic_package_version_file(
    "${CMAKE_CURRENT_BINARY_DIR}/LoRaMESHConfigVersion.cmake"
    VERSION ${PROJECT_VERSION} COMPATIBILITY SameMajorVersion)
install(FILES "${CMAKE_CURRENT_BINARY_DIR}/LoRaMESHConfig.cmake"
              "${CMAKE_CURRENT_BINARY_DIR}/LoRaMESHConfigVersion.cmake"
        DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/LoRaMESH)
