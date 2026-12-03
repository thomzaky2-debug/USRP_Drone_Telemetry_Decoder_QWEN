cmake_minimum_required(VERSION 3.16)
project(DroneTelemetryDecoder LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_AUTOMOC ON)          # MainWindow/SpectrumWidget use Q_OBJECT
set(CMAKE_AUTORCC ON)

option(ENABLE_UHD "Build the real UHD 4.8 X440 streaming path" OFF)
option(ENABLE_GUI "Build the Qt GUI (requires qtbase)" ON)

find_package(Threads REQUIRED)

# --- FFTW3 (single precision) -------------------------------------------------
find_path(FFTW3_INCLUDE_DIR fftw3.h)
find_library(FFTW3F_LIBRARY NAMES fftw3f)
if(NOT FFTW3_INCLUDE_DIR OR NOT FFTW3F_LIBRARY)
    message(FATAL_ERROR "FFTW3 (libfftw3-dev) not found")
endif()

add_library(core STATIC
    src/uhd_streamer.cpp
    src/channel_pipeline.cpp
    src/iq_processing.cpp
    src/gfsk_demod.cpp
    src/protocol_parser.cpp
    include/uhd_streamer.h
    include/channel_pipeline.h
)
target_include_directories(core PUBLIC include ${FFTW3_INCLUDE_DIR})
target_link_libraries(core PUBLIC Threads::Threads ${FFTW3F_LIBRARY})

# --- Optional: UHD 4.8 ---------------------------------------------------------
if(ENABLE_UHD)
    find_package(UHD REQUIRED)
    target_compile_definitions(core PUBLIC USE_UHD)
    target_link_libraries(core PUBLIC uhd)
endif()

add_executable(drone_decoder
    src/main.cpp
    include/mainwindow.h   # needed so AUTOMOC scans it for Q_OBJECT
)
target_link_libraries(drone_decoder PRIVATE core)

# --- Optional: Qt GUI ----------------------------------------------------------
if(ENABLE_GUI)
    find_package(Qt6 COMPONENTS Widgets QUIET)
    if(NOT Qt6_FOUND)
        find_package(Qt5 COMPONENTS Widgets REQUIRED)
        set(QT_LIB Qt5::Widgets)
        set(QT_VER Qt5)
    else()
        set(QT_LIB Qt6::Widgets)
        set(QT_VER Qt6)
    endif()

    target_sources(drone_decoder PRIVATE src/mainwindow.cpp)
    target_link_libraries(drone_decoder PRIVATE ${QT_LIB})
    target_compile_definitions(drone_decoder PRIVATE HAVE_QT)
    target_include_directories(drone_decoder PRIVATE include)
endif()

enable_testing()
add_test(NAME selftest COMMAND drone_decoder --selftest)
