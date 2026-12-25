cmake_minimum_required(VERSION 3.20)
project(driver_iosjoycon LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(LOCAL_FFMPEG_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../third_party/ffmpeg")

find_path(FFMPEG_INCLUDE_DIR libavcodec/avcodec.h
    HINTS "${LOCAL_FFMPEG_DIR}/include"
    REQUIRED
)
find_library(AVCODEC_LIBRARY avcodec
    HINTS "${LOCAL_FFMPEG_DIR}/lib"
    REQUIRED
)
find_library(AVUTIL_LIBRARY avutil
    HINTS "${LOCAL_FFMPEG_DIR}/lib"
    REQUIRED
)

add_library(driver_iosjoycon SHARED
    src/driver_entry.cpp
    src/driver_provider.cpp
    src/virtual_hmd.cpp
    src/joycon_controller.cpp
    src/hand_skeleton.cpp
    src/nvenc_encoder.cpp
)

# SteamVR exige exactamente driver_<nombre>.dll sin prefijo "lib"
set_target_properties(driver_iosjoycon PROPERTIES
    PREFIX ""
    OUTPUT_NAME "driver_iosjoycon"
)

target_compile_definitions(driver_iosjoycon PRIVATE
    WIN32_LEAN_AND_MEAN
    NOMINMAX
)

target_include_directories(driver_iosjoycon PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/include"
    "${CMAKE_CURRENT_SOURCE_DIR}/../third_party/openvr"
    "${FFMPEG_INCLUDE_DIR}"
)

target_link_libraries(driver_iosjoycon PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/../../target/release/pc_bridge_ffi.lib"
    "${AVCODEC_LIBRARY}"
    "${AVUTIL_LIBRARY}"
    d3d11
    d3dcompiler
    dxgi
    ws2_32
    userenv
    ntdll
    bcrypt
    advapi32
    setupapi
    hid
)

file(GLOB FFMPEG_RUNTIME_DLLS "${LOCAL_FFMPEG_DIR}/bin/*.dll")

# Copia automática de driver_iosjoycon.dll + DLLs de FFmpeg a resources/bin/win64/
add_custom_command(TARGET driver_iosjoycon POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E make_directory "${CMAKE_CURRENT_SOURCE_DIR}/resources/bin/win64"
    COMMAND ${CMAKE_COMMAND} -E copy_if_different
        "$<TARGET_FILE:driver_iosjoycon>"
        "${CMAKE_CURRENT_SOURCE_DIR}/resources/bin/win64/driver_iosjoycon.dll"
    COMMENT "Copiando driver_iosjoycon.dll a resources/bin/win64/"
)

foreach(FFMPEG_DLL ${FFMPEG_RUNTIME_DLLS})
    add_custom_command(TARGET driver_iosjoycon POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
            "${FFMPEG_DLL}"
            "${CMAKE_CURRENT_SOURCE_DIR}/resources/bin/win64/"
    )
endforeach()
