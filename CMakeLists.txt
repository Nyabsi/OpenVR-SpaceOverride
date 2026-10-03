cmake_minimum_required(VERSION 3.26)

if (POLICY CMP0141)
    cmake_policy(SET CMP0141 NEW)
    set(CMAKE_MSVC_DEBUG_INFORMATION_FORMAT "$<IF:$<AND:$<C_COMPILER_ID:MSVC>,$<CXX_COMPILER_ID:MSVC>>,$<$<CONFIG:Debug,RelWithDebInfo>:EditAndContinue>,$<$<CONFIG:Debug,RelWithDebInfo>:ProgramDatabase>>")
endif()

set(CMAKE_MODULE_PATH ${CMAKE_MODULE_PATH} "${CMAKE_SOURCE_DIR}/cmake/Modules/")

project(OpenVR-SpaceOverride LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# The Vulkan validation layer adds extra reporting that also surfaces validation
# issues originating from external sources (e.g. SteamVR).
option(ENABLE_VULKAN_VALIDATION "Enable Vulkan validation layers" OFF)
option(SPACEOVERRIDE_COPY_TO_BIN "Copy the driver and its resources to <source>/bin after building" ON)
option(SPACEOVERRIDE_WARNINGS_AS_ERRORS "Treat compiler warnings as errors" OFF)

set(OpenVR_ROOT ${CMAKE_SOURCE_DIR}/3rdparty/OpenVR)

find_package(OpenVR REQUIRED)

# Include rest of the CMake bindings
add_subdirectory(3rdparty)

message(STATUS "ENABLE_VULKAN_VALIDATION = ${ENABLE_VULKAN_VALIDATION}")

add_library(spaceoverride_common INTERFACE)
target_compile_features(spaceoverride_common INTERFACE cxx_std_20)
target_include_directories(spaceoverride_common INTERFACE "${CMAKE_SOURCE_DIR}/src")
target_compile_options(spaceoverride_common INTERFACE
    $<$<CXX_COMPILER_ID:MSVC>:/W4>
    $<$<CXX_COMPILER_ID:GNU,Clang,AppleClang>:-Wall -Wextra -Wpedantic -Wno-missing-field-initializers>
)
if (SPACEOVERRIDE_WARNINGS_AS_ERRORS)
    target_compile_options(spaceoverride_common INTERFACE
        $<$<CXX_COMPILER_ID:MSVC>:/WX>
        $<$<CXX_COMPILER_ID:GNU,Clang,AppleClang>:-Werror>
    )
endif()
if (WIN32)
    target_compile_definitions(spaceoverride_common INTERFACE NOMINMAX WIN32_LEAN_AND_MEAN)
endif()

if (WIN32)
    add_executable(OpenVR-SpaceOverride
        "src/Main.cpp"
        "src/core/Calibration.cpp"
        "src/core/Configuration.cpp"
        "src/core/ipc/IPCClient.cpp"
        "src/overlay/EmbeddedFiles.cpp"
        "src/overlay/ImGuiWindow.cpp"
        "src/overlay/UserInterface.cpp"
        "src/renderer/VulkanRenderer.cpp"
        "resources/winicon.rc"
    )

    target_include_directories(OpenVR-SpaceOverride PRIVATE
        "${CMAKE_SOURCE_DIR}/src/core"
        "${CMAKE_SOURCE_DIR}/src/core/ipc"
        "${CMAKE_SOURCE_DIR}/src/extension/ImGui/backends"
        "${CMAKE_SOURCE_DIR}/src/extension/OpenVR"
        "${CMAKE_SOURCE_DIR}/src/helper"
        "${CMAKE_SOURCE_DIR}/src/overlay"
        "${CMAKE_SOURCE_DIR}/src/renderer"
        "${CMAKE_SOURCE_DIR}/src/shared"
    )

    target_compile_definitions(OpenVR-SpaceOverride
        PRIVATE
            _HAS_DEPRECATED_NEGATORS=1
            _SILENCE_ALL_CXX17_DEPRECATION_WARNINGS
            $<$<BOOL:${ENABLE_VULKAN_VALIDATION}>:ENABLE_VULKAN_VALIDATION>
    )

    if (MSVC)
        target_compile_options(OpenVR-SpaceOverride PRIVATE /bigobj)
    endif()

    target_link_libraries(OpenVR-SpaceOverride
        PRIVATE
            OpenVR::API
            ImGui
            Eigen
            PicoJSON
    )
endif()

set(DRIVER_SOURCES
    "src/driver/DriverFactory.cpp"
    "src/driver/Hooking.cpp"
    "src/driver/InterfaceHookInjector.cpp"
    "src/driver/IPCServer.cpp"
    "src/driver/ServerTrackedDeviceProvider.cpp"
)

if (WIN32)
    list(APPEND DRIVER_SOURCES
        "src/driver/Hooking_Win32.cpp"
        "src/driver/IPCServer_Win32.cpp"
    )
endif()

if (UNIX)
    list(APPEND DRIVER_SOURCES
        "src/driver/Hooking_Linux.cpp"
        "src/driver/IPCServer_Linux.cpp"
    )
endif()

add_library(driver_spaceoverride SHARED ${DRIVER_SOURCES})

if (WIN32)
    target_link_libraries(driver_spaceoverride PRIVATE MinHook)
endif()

target_link_libraries(driver_spaceoverride
    PRIVATE
        spaceoverride_common
        OpenVR::Driver
)

set_target_properties(driver_spaceoverride PROPERTIES
    PREFIX ""
    CXX_VISIBILITY_PRESET hidden
    VISIBILITY_INLINES_HIDDEN ON
    MSVC_RUNTIME_LIBRARY "MultiThreadedDLL"
)

if (MINGW)
    target_link_options(OpenVR-SpaceOverride PRIVATE -static)
    target_link_options(driver_spaceoverride PRIVATE -static)
elseif (UNIX AND NOT APPLE)
    target_link_options(driver_spaceoverride PRIVATE -Wl,--exclude-libs,ALL -Wl,--no-undefined)

    include(CheckCXXSourceCompiles)
    set(CMAKE_REQUIRED_LINK_OPTIONS -static-libstdc++ -static-libgcc)
    check_cxx_source_compiles("#include <string>\nint main() { return static_cast<int>(std::string{}.size()); }" HAVE_STATIC_LIBSTDCXX)
    unset(CMAKE_REQUIRED_LINK_OPTIONS)

    option(SPACEOVERRIDE_STATIC_RUNTIME "Link libstdc++ and libgcc statically" ${HAVE_STATIC_LIBSTDCXX})
    if (SPACEOVERRIDE_STATIC_RUNTIME)
        target_link_options(driver_spaceoverride PRIVATE -static-libstdc++ -static-libgcc)
    else()
        message(STATUS "Static libstdc++ not used, the binaries will depend on this machine's C++ runtime")
    endif()
endif()

if (SPACEOVERRIDE_COPY_TO_BIN)
    set(CUSTOM_OUTPUT_DIR "${CMAKE_SOURCE_DIR}/bin")
    set(CUSTOM_DRIVER_DIR "${CUSTOM_OUTPUT_DIR}/driver")

    add_custom_command(
        TARGET driver_spaceoverride POST_BUILD
        COMMENT "Copying Driver, Resources & Manifest"
        COMMAND ${CMAKE_COMMAND} -E copy_directory ${CMAKE_SOURCE_DIR}/spaceoverride ${CUSTOM_DRIVER_DIR}
        COMMAND ${CMAKE_COMMAND} -E make_directory ${CUSTOM_DRIVER_DIR}/bin/${OpenVR_PLATFORM}
        COMMAND ${CMAKE_COMMAND} -E copy -t ${CUSTOM_DRIVER_DIR}/bin/${OpenVR_PLATFORM} $<TARGET_FILE:driver_spaceoverride>
    )
endif()

install(DIRECTORY spaceoverride/ DESTINATION driver)
install(TARGETS driver_spaceoverride
    RUNTIME DESTINATION driver/bin/${OpenVR_PLATFORM}
    LIBRARY DESTINATION driver/bin/${OpenVR_PLATFORM}
)
