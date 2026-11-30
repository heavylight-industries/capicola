# Host-side tests for the DSP core and HostLink control edits; no hardware:
#
#   cmake --preset host && cmake --build --preset host
#   ctest --preset host
#
# The CHECK-macro harness uses no test framework.

add_executable(capicola_tests
    capicola_tests.cpp)

target_include_directories(capicola_tests PRIVATE
    "${CMAKE_SOURCE_DIR}/lib"
    "${CMAKE_SOURCE_DIR}/src")   # jack_routing.h — firmware logic, no hardware

target_compile_options(capicola_tests PRIVATE -Wall -Wextra)

add_test(NAME capicola COMMAND capicola_tests)

# Pure routing, trigger edges, preset bytes and DAC switching order.
add_executable(jack_routing_tests jack_routing_tests.cpp)
target_include_directories(jack_routing_tests PRIVATE "${CMAKE_SOURCE_DIR}/src")
target_compile_options(jack_routing_tests PRIVATE -Wall -Wextra)
add_test(NAME jack_routing COMMAND jack_routing_tests)

add_executable(host_controls_tests
    host_controls_tests.cpp
    "${ALCHEMY_SDK_DIR}/framework/src/surface/pager.cpp")
target_include_directories(host_controls_tests PRIVATE
    "${CMAKE_SOURCE_DIR}/src"
    "${CMAKE_SOURCE_DIR}/src/hal"
    "${ALCHEMY_SDK_DIR}/stubs"
    "${ALCHEMY_SDK_DIR}/hardware/alchemy-lab/v2/include"
    "${ALCHEMY_SDK_DIR}/framework/include"
    "${ALCHEMY_SDK_DIR}/hardware/include")
target_compile_options(host_controls_tests PRIVATE -Wall -Wextra -Werror)
add_test(NAME host_controls COMMAND host_controls_tests)

# Offline A/B renderer (not a test): blend_render <out.wav> [input.wav]
add_executable(blend_render blend_render.cpp)
target_include_directories(blend_render PRIVATE "${CMAKE_SOURCE_DIR}/lib")
target_compile_options(blend_render PRIVATE -O2 -Wall -Wextra)

# Offline render of the feedback loop with the diffuser (not a test):
#   diffuse_render <out.wav> <diffusion> <spread> [feedback] [input.wav] [pitch] [stretch]
add_executable(diffuse_render diffuse_render.cpp)
target_include_directories(diffuse_render PRIVATE "${CMAKE_SOURCE_DIR}/lib")
target_compile_options(diffuse_render PRIVATE -O2 -Wall -Wextra)

# Compile the real audio engine; only hardware timing and section placement
# are stubbed. Identical stereo input must survive concurrent slice requests.
find_package(Threads REQUIRED)
add_executable(audio_engine_tests
    audio_engine_tests.cpp
    "${CMAKE_SOURCE_DIR}/src/audio/audio_engine.cpp")
target_include_directories(audio_engine_tests PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/stubs"
    "${CMAKE_SOURCE_DIR}/src/audio"
    "${CMAKE_SOURCE_DIR}/src/hal"
    "${CMAKE_SOURCE_DIR}/lib")
target_compile_options(audio_engine_tests PRIVATE -O1 -Wall -Wextra)
target_link_libraries(audio_engine_tests PRIVATE Threads::Threads)
add_test(NAME audio_engine COMMAND audio_engine_tests)
