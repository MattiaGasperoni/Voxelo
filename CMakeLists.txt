cmake_minimum_required(VERSION 3.21)
project(PointCloudStudio VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

set(CMAKE_AUTOMOC ON)

find_package(Qt6 REQUIRED COMPONENTS Widgets OpenGLWidgets)
find_package(Eigen3 CONFIG REQUIRED)

add_executable(pcstudio src/main.cpp)

target_link_libraries(pcstudio PRIVATE
    Qt6::Widgets
    Qt6::OpenGLWidgets
    Eigen3::Eigen
)

# Windows: copia le DLL di Qt accanto all'eseguibile dopo la build
if(WIN32)
    find_program(WINDEPLOYQT windeployqt HINTS "${Qt6_DIR}/../../../bin")
    if(WINDEPLOYQT)
        add_custom_command(TARGET pcstudio POST_BUILD
            COMMAND "${WINDEPLOYQT}" --no-translations "$<TARGET_FILE:pcstudio>"
            COMMENT "Running windeployqt")
    endif()
endif()
