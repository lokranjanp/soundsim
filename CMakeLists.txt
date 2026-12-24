cmake_minimum_required(VERSION 3.20)
project(soundsim CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()

# The simulator is compute heavy (it runs physics at ~96 kHz); optimise even debug builds a bit.
set(CMAKE_CXX_FLAGS_DEBUG "-O1 -g")
set(CMAKE_CXX_FLAGS_RELEASE "-O3 -DNDEBUG")

add_executable(soundsim
        src/main.cpp
        src/cli/theme.cpp
        src/cli/cockpit.cpp
        src/core/config.cpp
        src/core/presets.cpp
        src/sim/network.cpp
        src/sim/engine.cpp
        src/sim/mixer.cpp
        src/app/scenario.cpp
        src/app/simulator.cpp
        src/io/wav.cpp
        src/io/audio_out.cpp
        src/analysis/analysis.cpp
        src/analysis/identifier.cpp
)
target_include_directories(soundsim PRIVATE src)
target_compile_options(soundsim PRIVATE -Wall -Wextra -Wno-unused-parameter)

find_package(Threads REQUIRED)
target_link_libraries(soundsim PRIVATE Threads::Threads)

if(APPLE)
    target_link_libraries(soundsim PRIVATE "-framework AudioToolbox" "-framework CoreFoundation")
endif()
