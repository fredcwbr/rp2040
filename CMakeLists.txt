cmake_minimum_required(VERSION 3.16)
project(rp2040_sim LANGUAGES CXX C)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_C_STANDARD 11)

add_library(rp2040_core STATIC
    src/rp2040_cpu.cpp
    src/rp2040_bus.cpp
    src/rp2040_periph.cpp
    src/rp2040_usb.cpp
    src/rp2040_pio.cpp
    src/rp2040_sd.cpp
    src/rp2040_ds1307.cpp
    src/rp2040_loader.cpp
    src/rp2040_console.cpp
)

target_include_directories(rp2040_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_compile_options(rp2040_core PRIVATE -O2 -Wall -Wextra -Wno-unused-parameter)

add_executable(rp2040_sim src/main.cpp)
target_link_libraries(rp2040_sim PRIVATE rp2040_core util)
target_compile_options(rp2040_sim PRIVATE -O2 -Wall -Wextra -Wno-unused-parameter)

add_executable(mk_sd_image tools/mk_sd_image.cpp)
target_compile_options(mk_sd_image PRIVATE -O2 -Wall -Wextra)

add_executable(test_rp2040_sim tests/test_rp2040_sim.cpp)
target_link_libraries(test_rp2040_sim PRIVATE rp2040_core util)
target_compile_options(test_rp2040_sim PRIVATE -O2 -Wall -Wextra -Wno-unused-parameter)

enable_testing()
add_test(NAME rp2040_unit_tests COMMAND test_rp2040_sim)
