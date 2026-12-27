cmake_minimum_required(VERSION 3.20)
project(uds_isotp_ecu_sim C CXX)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(MSVC)
  add_compile_options(/W4 /D_CRT_SECURE_NO_WARNINGS)
else()
  add_compile_options(-Wall -Wextra)
endif()

enable_testing()

# ISO-TP: portable C, no heap, no OS calls
set(TEST_LIBS "")
if(EXISTS ${CMAKE_SOURCE_DIR}/src/isotp/isotp.c)
  add_library(isotp STATIC src/isotp/isotp.c)
  target_include_directories(isotp PUBLIC include)
  list(APPEND TEST_LIBS isotp)
endif()

# CAN buses, UDS ECU simulator and client (C++17): everything under src/bus and src/uds
file(GLOB UDSSIM_SRC CONFIGURE_DEPENDS src/bus/*.cpp src/uds/*.cpp)
if(UDSSIM_SRC)
  find_package(Threads REQUIRED)
  add_library(udssim STATIC ${UDSSIM_SRC})
  target_include_directories(udssim PUBLIC include)
  target_link_libraries(udssim PUBLIC isotp Threads::Threads)
  set(TEST_LIBS udssim)
endif()

# every tests/test_*.c and tests/test_*.cpp is one CTest test
file(GLOB TEST_SRC CONFIGURE_DEPENDS tests/test_*.c tests/test_*.cpp)
foreach(src ${TEST_SRC})
  get_filename_component(name ${src} NAME_WE)
  add_executable(${name} ${src})
  target_include_directories(${name} PRIVATE tests)
  target_link_libraries(${name} PRIVATE ${TEST_LIBS})
  add_test(NAME ${name} COMMAND ${name})
endforeach()

# needs a vcan0 interface; exits with 77 (reported as skipped) when there is none, as on Windows
if(TARGET test_socketcan)
  set_tests_properties(test_socketcan PROPERTIES SKIP_RETURN_CODE 77)
endif()

# command line tools
foreach(tool uds_cli ecu_sim)
  if(EXISTS ${CMAKE_SOURCE_DIR}/src/tools/${tool}.cpp)
    add_executable(${tool} src/tools/${tool}.cpp)
    target_link_libraries(${tool} PRIVATE udssim)
  endif()
endforeach()
