cmake_minimum_required(VERSION 3.24)
project(dbw_f446 VERSION 0.1.0 LANGUAGES C)

option(DBW_ENABLE_MOTOR "Compile the isolated-bench motor output path" OFF)
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

add_library(dbw_core STATIC src/config.c src/control.c src/can.c src/storage.c src/service.c)
target_include_directories(dbw_core PUBLIC src)
set(dbw_warnings -Wall -Wextra -Wconversion -Wshadow -Wstrict-prototypes -Werror)
target_compile_options(dbw_core PRIVATE ${dbw_warnings})

if(CMAKE_SYSTEM_NAME STREQUAL "Generic")
    enable_language(ASM)
    if(DBW_ENABLE_MOTOR)
        set(image dbw-f446-bench-actuator)
    else()
        set(image dbw-f446-monitor)
    endif()
    add_executable(${image} board/main.c board/f446.c vendor/device/startup_stm32f446xx.s)
    set_target_properties(${image} PROPERTIES SUFFIX ".elf")
    target_link_libraries(${image} PRIVATE dbw_core)
    target_include_directories(${image} SYSTEM PRIVATE vendor/device vendor/core)
    target_compile_definitions(${image} PRIVATE DBW_ENABLE_MOTOR=$<BOOL:${DBW_ENABLE_MOTOR}>)
    target_compile_options(${image} PRIVATE "$<$<COMPILE_LANGUAGE:C>:${dbw_warnings}>")
    get_filename_component(gcc_bin "${CMAKE_C_COMPILER}" DIRECTORY)
    get_filename_component(gcc_root "${gcc_bin}" DIRECTORY)
    set(debug_paths "-ffile-prefix-map=${CMAKE_CURRENT_SOURCE_DIR}=."
                    "-ffile-prefix-map=${CMAKE_CURRENT_BINARY_DIR}=./build"
                    "-ffile-prefix-map=${gcc_root}=./toolchain")
    target_compile_options(dbw_core PRIVATE ${debug_paths})
    target_compile_options(${image} PRIVATE ${debug_paths})
    target_compile_options(dbw_core PRIVATE -g -ffunction-sections -fdata-sections)
    target_compile_options(${image} PRIVATE -g -ffunction-sections -fdata-sections)
    set(linker_script "${CMAKE_CURRENT_SOURCE_DIR}/board/stm32f446re.ld")
    set_property(TARGET ${image} APPEND PROPERTY LINK_DEPENDS "${linker_script}")
    target_link_options(${image} PRIVATE -nostartfiles --specs=nano.specs
        "-T${linker_script}" -Wl,--gc-sections,-Map,${image}.map,--print-memory-usage)
    add_custom_command(TARGET ${image} POST_BUILD
        COMMAND "${CMAKE_OBJCOPY}" -O ihex "$<TARGET_FILE:${image}>" "${image}.hex"
        COMMAND "${CMAKE_SIZE}" "$<TARGET_FILE:${image}>"
        BYPRODUCTS "${image}.hex"
        VERBATIM)
else()
    enable_testing()
    add_executable(dbw_tests tests/test_dbw.c)
    target_link_libraries(dbw_tests PRIVATE dbw_core)
    target_compile_options(dbw_tests PRIVATE ${dbw_warnings})
    add_test(NAME dbw_logic COMMAND dbw_tests)
endif()
