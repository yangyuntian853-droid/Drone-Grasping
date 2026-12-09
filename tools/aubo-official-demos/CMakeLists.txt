cmake_minimum_required(VERSION 3.16)
project(aubo_official_demos LANGUAGES CXX)

set(AUBO_SDK_DIR "" CACHE PATH "Root of the installed Windows AUBO SDK")
find_package(aubo_sdk CONFIG REQUIRED PATHS "${AUBO_SDK_DIR}" NO_DEFAULT_PATH)
find_package(Threads REQUIRED)

set(sdk_examples "${AUBO_SDK_DIR}/share/example")
set(demo_bin "${CMAKE_BINARY_DIR}/bin")
foreach(demo IN ITEMS example_movel_i5 example_servoj)
    set(source "${sdk_examples}/c++/${demo}.cpp")
    file(STRINGS "${source}" loopback REGEX "^#define +LOCAL_IP +\"127[.]0[.]0[.]1\"")
    if(NOT loopback)
        message(FATAL_ERROR "The original ${demo} must target localhost for AuboSim")
    endif()
    add_executable(${demo} "${source}")
    target_compile_features(${demo} PRIVATE cxx_std_17)
    target_compile_options(${demo} PRIVATE "$<$<CXX_COMPILER_ID:MSVC>:/utf-8>")
    target_link_libraries(${demo} PRIVATE aubo_sdk::aubo_sdk Threads::Threads)
    set_target_properties(${demo} PROPERTIES RUNTIME_OUTPUT_DIRECTORY "${demo_bin}"
        RUNTIME_OUTPUT_DIRECTORY_RELEASE "${demo_bin}")
    add_custom_command(TARGET ${demo} POST_BUILD COMMAND ${CMAKE_COMMAND} -E copy_if_different
        "$<TARGET_FILE:aubo_sdk::aubo_sdk>" "$<TARGET_FILE_DIR:${demo}>" VERBATIM)
endforeach()

configure_file("${sdk_examples}/trajs/record6.offt" "${CMAKE_BINARY_DIR}/trajs/record6.offt" COPYONLY)
