cmake_minimum_required(VERSION 3.20)
project(Phyano VERSION 1.2.0 LANGUAGES CXX RC)

# release builds pass -DPHYANO_VERSION=x.y.z (from the git tag); the updater compares it with GitHub Releases
set(PHYANO_VERSION "${PROJECT_VERSION}" CACHE STRING "version string shown in the app")

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

include(FetchContent)
FetchContent_Declare(imgui
  GIT_REPOSITORY https://github.com/ocornut/imgui.git
  GIT_TAG v1.91.8
  GIT_SHALLOW TRUE)
FetchContent_MakeAvailable(imgui)

add_library(imgui STATIC
  ${imgui_SOURCE_DIR}/imgui.cpp
  ${imgui_SOURCE_DIR}/imgui_draw.cpp
  ${imgui_SOURCE_DIR}/imgui_tables.cpp
  ${imgui_SOURCE_DIR}/imgui_widgets.cpp
  ${imgui_SOURCE_DIR}/backends/imgui_impl_win32.cpp
  ${imgui_SOURCE_DIR}/backends/imgui_impl_dx11.cpp)
target_include_directories(imgui PUBLIC ${imgui_SOURCE_DIR} ${imgui_SOURCE_DIR}/backends)

set(PHY_OPT /utf-8 /W3 /O2 /Oi /arch:AVX2 /fp:fast /GS- /MP /D_CRT_SECURE_NO_WARNINGS /DNOMINMAX /DWIN32_LEAN_AND_MEAN)

add_library(phyano_core STATIC
  src/core/piano_model.cpp
  src/core/string_fd.cpp
  src/core/fft.cpp
  src/core/soundboard.cpp
  src/core/room.cpp
  src/core/convolver.cpp
  src/core/midi_file.cpp
  src/core/engine.cpp
  src/core/offline.cpp
  src/core/gpu_strings.cpp
  src/core/preset_io.cpp
  src/core/voicing.cpp
  src/core/mech.cpp
  src/core/i18n.cpp)
target_compile_options(phyano_core PRIVATE ${PHY_OPT})
target_link_libraries(phyano_core PUBLIC d3d11 dxgi d3dcompiler)

add_executable(phyano_cli src/cli/cli_main.cpp)
target_compile_options(phyano_cli PRIVATE ${PHY_OPT})
target_link_libraries(phyano_cli PRIVATE phyano_core)

if(EXISTS ${CMAKE_SOURCE_DIR}/src/app/main.cpp)
  add_executable(phyano WIN32
    src/app/main.cpp
    src/app/audio_out.cpp
    src/app/midi_in.cpp
    src/app/renderer3d.cpp
    src/app/grand_case.cpp
    src/app/ui.cpp
    src/app/settings.cpp
    src/app/updater.cpp
    src/app/video_export.cpp
    src/app/app.rc)
  target_compile_options(phyano PRIVATE ${PHY_OPT})
  target_link_libraries(phyano PRIVATE phyano_core imgui ole32 winmm comdlg32 avrt shell32 uuid winhttp mfplat mfreadwrite mfuuid)
  target_compile_definitions(phyano PRIVATE PHYANO_VERSION="${PHYANO_VERSION}")
endif()
