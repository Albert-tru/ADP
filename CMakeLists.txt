cmake_minimum_required(VERSION 3.20)

project(adp VERSION 0.2.0 LANGUAGES CXX)

option(ADP_BUILD_TESTS "Build ADP C++ tests" ON)
option(ADP_ENABLE_SANITIZERS "Enable AddressSanitizer and UndefinedBehaviorSanitizer" OFF)

include(CTest)
add_subdirectory(cpp)
