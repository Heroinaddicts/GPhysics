# PhysX 5.9.1's top-level build changes the parent's build configurations and writes
# PxConfig.h into the source tree. Use its individual CPU project manifests
# instead, with the same static-library defines shared by the SDK and client.
include(FetchContent)
# The Windows manifests still install optional PDBs even with PX_ENABLE_INSTALL
# off. Only build archives required by GPhysics and skip the SDK install rules.
set_property(DIRECTORY PROPERTY EXCLUDE_FROM_ALL TRUE)
set(gphysics_physx_revision 4f5f47733d72bc0966af6b1e469eb76acbae7d69)
FetchContent_Declare(gamesprout_physx
    URL "https://codeload.github.com/NVIDIA-Omniverse/PhysX/tar.gz/${gphysics_physx_revision}"
    URL_HASH SHA256=44f5d3349db4107335cf8acf3178fe6d398393e70e6ea3bd059765ab4e353510
    DOWNLOAD_EXTRACT_TIMESTAMP TRUE
    SOURCE_SUBDIR physx/include)
FetchContent_MakeAvailable(gamesprout_physx)

set(PHYSX_ROOT_DIR "${gamesprout_physx_SOURCE_DIR}/physx")
# A local FETCHCONTENT_SOURCE_DIR override bypasses the archive hash. Refuse
# to label a different SDK version with the revision used by mesh caches.
set(version_header "${PHYSX_ROOT_DIR}/include/foundation/PxPhysicsVersion.h")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${version_header}")
file(STRINGS "${version_header}" version_lines REGEX "^#define PX_PHYSICS_VERSION_(MAJOR|MINOR|BUGFIX)[ \t]+[0-9]+")
string(REGEX MATCHALL "[0-9]+" sdk_version "${version_lines}")
if(NOT sdk_version STREQUAL "5;9;1")
    message(FATAL_ERROR "GPhysics requires NVIDIA PhysX 5.9.1 in ${PHYSX_ROOT_DIR}")
endif()

set(PROJECT_CMAKE_FILES_DIR source/compiler/cmake)
set(PUBLIC_RELEASE 1)
set(PX_ENABLE_INSTALL OFF)
set(PX_GENERATE_STATIC_LIBRARIES ON)
set(PX_GENERATE_GPU_PROJECTS OFF)
set(PX_GENERATE_GPU_PROJECTS_ONLY OFF)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
set(CMAKE_UNITY_BUILD OFF)
set(CMAKE_CXX_STANDARD 17)
set(PHYSX_LIBTYPE_DEFS PX_PHYSX_STATIC_LIB)
set(physx_defines PX_PHYSX_STATIC_LIB PX_PUBLIC_RELEASE=1 DISABLE_CUDA_PHYSX
    PX_SUPPORT_PVD=0 PX_SUPPORT_OMNI_PVD=0 PX_NVTX=0
    "$<$<CONFIG:Debug>:PX_DEBUG=1;PX_CHECKED=1>")
if(WIN32)
    set(TARGET_BUILD_PLATFORM windows)
    # The Windows SDK has no ARM64 SIMD implementation. Use its scalar math
    # path consistently, including PxSIMDHelpers in client translation units.
    set(physx_arch "${CMAKE_CXX_COMPILER_ARCHITECTURE_ID}")
    if(NOT physx_arch)
        set(physx_arch "${CMAKE_SYSTEM_PROCESSOR}")
    endif()
    if(physx_arch MATCHES "^(arm64|ARM64|aarch64)$")
        set(physx_windows_arm64 TRUE)
        list(APPEND physx_defines PX_SIMD_DISABLED)
    endif()
    set(PHYSX_WINDOWS_COMPILE_DEFS WIN32 _CRT_SECURE_NO_WARNINGS _CRT_NONSTDC_NO_DEPRECATE
        _WINSOCK_DEPRECATED_NO_WARNINGS)
else()
    set(TARGET_BUILD_PLATFORM linux)
endif()

set(physx_targets PhysXFoundation LowLevel LowLevelAABB LowLevelDynamics PhysXTask
    SceneQuery SimulationController PhysXPvdSDK PhysXCommon PhysX PhysXCooking PhysXExtensions)
foreach(part IN LISTS physx_targets)
    include("${PHYSX_ROOT_DIR}/${PROJECT_CMAKE_FILES_DIR}/${part}.cmake")
    target_compile_definitions(${part} PRIVATE ${physx_defines})
    if(MSVC)
        target_compile_options(${part} PRIVATE /bigobj /MP4 /WX-)
    else()
        target_compile_options(${part} PRIVATE -fno-strict-aliasing)
    endif()
    set_target_properties(${part} PROPERTIES FOLDER "GPhysics/PhysX")
endforeach()

if(physx_windows_arm64)
    # 5.9.1's serialization table lacks Windows ARM64. Assign its own tag
    # instead of claiming compatibility with an x64 or Linux binary stream.
    set(serial_dir "${PHYSX_ROOT_DIR}/source/physxextensions/src/serialization")
    set(serial_source "${serial_dir}/SnSerialUtils.cpp")
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${serial_source}")
    file(READ "${serial_source}" serial)
    string(REPLACE "SN_NUM_BINARY_PLATFORMS 9" "SN_NUM_BINARY_PLATFORMS 10" serial "${serial}")
    string(REPLACE "PX_MAKE_FOURCC('L','A','6','4')"
        "PX_MAKE_FOURCC('L','A','6','4'), PX_MAKE_FOURCC('W','A','6','4')" serial "${serial}")
    string(REPLACE "\"linuxaarch64\"" "\"linuxaarch64\", \"windowsarm64\"" serial "${serial}")
    string(REPLACE "return sBinaryPlatformTags[8];"
        "return sBinaryPlatformTags[8];\n#elif PX_WINDOWS_FAMILY && PX_A64\n    return sBinaryPlatformTags[9];"
        serial "${serial}")
    set(patched_source "${CMAKE_CURRENT_BINARY_DIR}/SnSerialUtilsWinArm64.cpp")
    file(CONFIGURE OUTPUT "${patched_source}" CONTENT "// Modified for Windows ARM64 by GPhysics.\n${serial}" @ONLY)
    set_source_files_properties("${serial_source}" PROPERTIES HEADER_FILE_ONLY TRUE)
    set_source_files_properties("${patched_source}" PROPERTIES INCLUDE_DIRECTORIES "${serial_dir}")
    target_sources(PhysXExtensions PRIVATE "${patched_source}")
endif()

add_library(GPhysicsPhysX INTERFACE)
target_compile_definitions(GPhysicsPhysX INTERFACE ${physx_defines}
    GPHYSICS_PHYSX_REVISION="${gphysics_physx_revision}")
target_include_directories(GPhysicsPhysX SYSTEM INTERFACE "${PHYSX_ROOT_DIR}/include")
target_link_libraries(GPhysicsPhysX INTERFACE PhysXExtensions PhysXCooking PhysX PhysXPvdSDK PhysXCommon PhysXFoundation)
if(WIN32)
    target_link_libraries(GPhysicsPhysX INTERFACE ws2_32)
else()
    find_package(Threads REQUIRED)
    target_link_libraries(GPhysicsPhysX INTERFACE Threads::Threads ${CMAKE_DL_LIBS})
endif()
