cmake_minimum_required(VERSION 3.10)
project(ARNC_RTOS_HAL VERSION 2.5)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED True)
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -O3 -Wall -Wextra")

include_directories(include)

add_executable(arnc_sim
    src/main.cpp
    src/hal_audio_sim.cpp
    src/dsp_pipeline.cpp
    src/telemetry_tx.cpp
)

find_package(Threads REQUIRED)
target_link_libraries(arnc_sim Threads::Threads)
