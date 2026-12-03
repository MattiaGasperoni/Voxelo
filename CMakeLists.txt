cmake_minimum_required(VERSION 3.21)
project(Voxelo VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
set(CMAKE_AUTOMOC ON)
# FROCIO
# MSVC: sorgenti UTF-8 (accenti nelle stringhe)
add_compile_options("$<$<CXX_COMPILER_ID:MSVC>:/utf-8>")

function(voxelo_set_warnings target)
    if(MSVC)
        target_compile_options(${target} PRIVATE /W4 /permissive-)
    else()
        target_compile_options(${target} PRIVATE -Wall -Wextra -Wpedantic)
    endif()
endfunction()

find_package(Qt6 REQUIRED COMPONENTS Widgets OpenGL OpenGLWidgets)
find_package(Eigen3 CONFIG REQUIRED)

# ---------------------------------------------------------------------------
# Libreria core: nessuna dipendenza da Qt (solo Eigen + standard library)
# ---------------------------------------------------------------------------
add_library(voxelo_core STATIC
    src/core/PointCloud.h
    src/core/PointCloudIO.h
    src/core/PointCloudIO.cpp
    src/core/Voxelize.h
    src/core/Voxelize.cpp
    src/core/PlaneCut.h
    src/core/PlaneCut.cpp
)
target_include_directories(voxelo_core PUBLIC src)
target_link_libraries(voxelo_core PUBLIC Eigen3::Eigen)
voxelo_set_warnings(voxelo_core)

# ---------------------------------------------------------------------------
# Applicazione (GUI Qt)
# ---------------------------------------------------------------------------
add_executable(voxelo
    src/main.cpp
    src/gui/MainWindow.h
    src/gui/MainWindow.cpp
    src/gui/PointCloudWidget.h
    src/gui/PointCloudWidget.cpp
    src/gui/CutPanel.h
    src/gui/CutPanel.cpp
)
target_link_libraries(voxelo PRIVATE
    voxelo_core
    Qt6::Widgets
    Qt6::OpenGL
    Qt6::OpenGLWidgets
)

target_compile_definitions(voxelo PRIVATE
VOXELO_DATA_DIR="${CMAKE_SOURCE_DIR}/data/point_cloud")

voxelo_set_warnings(voxelo)

# Windows: copia le DLL di Qt accanto all'eseguibile dopo la build
if(WIN32)
    find_program(WINDEPLOYQT windeployqt HINTS "${Qt6_DIR}/../../../bin")
    if(WINDEPLOYQT)
        add_custom_command(TARGET voxelo POST_BUILD
            COMMAND "${WINDEPLOYQT}" --no-translations "$<TARGET_FILE:voxelo>"
            COMMENT "Running windeployqt")
    endif()
endif()