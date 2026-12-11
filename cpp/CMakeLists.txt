find_package(Threads REQUIRED)

add_library(adp_core
  src/common/crc32.cpp
  src/common/sensor_clock.cpp
  src/recorder/async_recorder.cpp
  src/recorder/payload_buffer_pool.cpp
  src/replay/indexed_replay_reader.cpp
  src/replay/replay_scheduler.cpp
  src/simulator/fault_injector.cpp
  src/simulator/payload_generator.cpp
  src/storage/chunk_store.cpp
  src/storage/chunk_writer.cpp
  src/storage/disk_chunk_store.cpp
  src/storage/frame_codec.cpp
  src/synchronizer/approximate_synchronizer.cpp
)

add_library(adp::core ALIAS adp_core)

target_include_directories(adp_core
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

target_compile_features(adp_core PUBLIC cxx_std_20)
target_link_libraries(adp_core PUBLIC Threads::Threads)

if(MSVC)
  target_compile_options(adp_core PRIVATE /W4 /permissive-)
else()
  target_compile_options(adp_core PRIVATE -Wall -Wextra -Wpedantic -Wconversion -Wshadow)
endif()

if(ADP_ENABLE_SANITIZERS AND NOT MSVC)
  target_compile_options(adp_core PUBLIC -fsanitize=address,undefined -fno-omit-frame-pointer)
  target_link_options(adp_core PUBLIC -fsanitize=address,undefined)
endif()

add_executable(adp_simulator apps/adp_simulator.cpp)
target_link_libraries(adp_simulator PRIVATE adp::core)
target_compile_features(adp_simulator PRIVATE cxx_std_20)

if(ADP_BUILD_TESTS AND BUILD_TESTING)
  add_executable(adp_core_tests tests/core_tests.cpp)
  target_link_libraries(adp_core_tests PRIVATE adp::core)
  target_compile_features(adp_core_tests PRIVATE cxx_std_20)
  add_test(NAME adp_core_tests COMMAND adp_core_tests)
endif()
