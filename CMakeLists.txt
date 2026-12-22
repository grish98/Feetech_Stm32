cmake_minimum_required(VERSION 3.22)


# Setup compiler settings
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)

# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Set the project name
set(CMAKE_PROJECT_NAME Feetech_Stm32)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})

# Protocol and service sources shared by firmware and host tests
set(DRIVER_SOURCES
    Lib/STS_Servo/Src/sts_protocol.c
    Lib/STS_Servo/Src/sts_servo.c
    Lib/STS_Servo/Src/sts_servo_cmd.c
)

# Firmware only
set(FIRMWARE_SOURCES
    Lib/STS_Servo/Src/sts_ring_buffer.c
    Lib/STS_Servo/Src/sts_dma_sampler.c
    Core/Src/main.c
    Core/Src/stm32f1xx_it.c
    Lib/STS_Servo/Ports/sts_ports_stm32.c
    App/Src/app_main.c 
    Segger_RTT/SEGGER_RTT_printf.c
    Segger_RTT/SEGGER_RTT.c    
    Hardware_Tests/Hw_Tests.c  
    Hardware_Tests/Hw_utils.c    
    Hardware_Tests/Hw_report.c
)

# PC Only 
set(TEST_PROTOCOL_SOURCES
    Tests/test_runner_protocol.c
    Tests/test_sts_protocol.c
    Tests/test_sts_utils.c
    Tests/Unity/unity.c
)

set(TEST_SERVO_SOURCES
    Tests/test_runner_servo.c
    Tests/test_sts_servo.c
    Tests/Unity/unity.c
    Tests/test_sts_utils.c
)

# The ring module stands alone: linking only its own source keeps it that way
set(TEST_RING_BUFFER_SOURCES
    Tests/test_runner_ring_buffer.c
    Tests/test_sts_ring_buffer.c
    Tests/Unity/unity.c
    Lib/STS_Servo/Src/sts_ring_buffer.c
)

# So does the circular DMA sampler
set(TEST_DMA_SAMPLER_SOURCES
    Tests/test_runner_dma_sampler.c
    Tests/test_sts_dma_sampler.c
    Tests/Unity/unity.c
    Lib/STS_Servo/Src/sts_dma_sampler.c
)

set(TEST_SCRIPT_FAIL_SOURCES
    Tests/test_runner_script_fail.c
    Tests/test_sts_utils.c
    Tests/Unity/unity.c
)

# The on-target suite's run accounting stands alone: no HAL, RTT or port
set(TEST_HW_REPORT_SOURCES
    Tests/test_runner_hw_report.c
    Tests/test_hw_report.c
    Tests/Unity/unity.c
    Hardware_Tests/Hw_report.c
)

# The example application's start-up, with HAL, RTT, port and stress runner faked
set(TEST_APP_SOURCES
    Tests/test_runner_app.c
    Tests/test_app_main.c
    Tests/test_sts_utils.c
    Tests/Unity/unity.c
    App/Src/app_main.c
)

# Project sources are built with this warning set. Vendor and generated code keep the toolchain's flags.
option(STS_WARNINGS_AS_ERRORS "Fail the build on a warning in project sources" ON)
set(STS_STRICT_WARNINGS -Wall -Wextra -Wpedantic -Wshadow -Wconversion)
if(STS_WARNINGS_AS_ERRORS)
    list(APPEND STS_STRICT_WARNINGS -Werror)
endif()

# Detect if we are using the ARM Toolchain or Native (Windows)
if(CMAKE_C_COMPILER MATCHES "arm-none-eabi")
    set(IS_ARM_BUILD TRUE)
    enable_language(C ASM)
else()
    set(IS_ARM_BUILD FALSE)
    enable_language(C)
endif()


if(IS_ARM_BUILD)
    message("Configuring for STM32 (ARM)")

    list(APPEND FIRMWARE_SOURCES "startup_stm32f103xb.s")

    add_executable(${CMAKE_PROJECT_NAME} ${FIRMWARE_SOURCES} ${DRIVER_SOURCES})
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE STM32F103xB)

    set_source_files_properties(
        ${DRIVER_SOURCES}
        Lib/STS_Servo/Src/sts_ring_buffer.c
        Lib/STS_Servo/Src/sts_dma_sampler.c
        Lib/STS_Servo/Ports/sts_ports_stm32.c
        App/Src/app_main.c
        Hardware_Tests/Hw_Tests.c
        Hardware_Tests/Hw_utils.c
        Hardware_Tests/Hw_report.c
        PROPERTIES COMPILE_OPTIONS "${STS_STRICT_WARNINGS}"
    )

    # Bench checks of the on-target suite's own run accounting. Both are off in normal builds.
    option(HW_FORCE_SETUP_FAILURE "On-target suite reports every setup as failed" OFF)
    option(HW_FORCE_TEARDOWN_FAILURE "On-target suite reports every teardown as failed" OFF)
    if(HW_FORCE_SETUP_FAILURE)
        target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE HW_FORCE_SETUP_FAILURE)
    endif()
    if(HW_FORCE_TEARDOWN_FAILURE)
        target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE HW_FORCE_TEARDOWN_FAILURE)
    endif()

    # Stress runs the application starts with. Empty keeps the application's own default.
    set(APP_STRESS_RUN_COUNT "" CACHE STRING "Number of stress runs at start-up")
    if(APP_STRESS_RUN_COUNT)
        target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE APP_STRESS_RUN_COUNT=${APP_STRESS_RUN_COUNT}U)
    endif()
    #target_link_options(${CMAKE_PROJECT_NAME} PRIVATE 
    #    "-T${CMAKE_CURRENT_SOURCE_DIR}/STM32F103XX_FLASH.ld"
    #)

    add_subdirectory(cmake/stm32cubemx)
    target_link_libraries(${CMAKE_PROJECT_NAME} stm32cubemx)
    target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE 
        Core/Inc
        Lib/STS_Servo/Inc  
        Lib/STS_Servo/Ports
        App/Inc
        Segger_RTT
        Hardware_Tests

    )
else()
    message("Configuring for Native (Windows/Host)")

    enable_testing()

    option(STS_SANITIZE "Build the host tests with the address and undefined-behaviour sanitizers" OFF)
    option(STS_COVERAGE "Build the host tests with coverage instrumentation" OFF)

    # ---  Protocol Test Executable ---
    add_executable(test_protocol ${TEST_PROTOCOL_SOURCES} ${DRIVER_SOURCES})
    target_include_directories(test_protocol PRIVATE 
        Lib/STS_Servo/Inc
        Tests           
        Tests/Unity
        App/Inc

    )
    add_test(NAME ProtocolTests COMMAND test_protocol)

    # ---  Servo Test Executable ---
    add_executable(test_servo ${TEST_SERVO_SOURCES} ${DRIVER_SOURCES})
    target_include_directories(test_servo PRIVATE 
        Lib/STS_Servo/Inc
        Tests           
        Tests/Unity
        App/Inc

    )
    target_compile_definitions(test_servo PRIVATE UNIT_TESTING)
    add_test(NAME ServoTests COMMAND test_servo)

    # ---  Servo tests again with 1-byte enums, as arm-none-eabi builds the firmware ---
    add_executable(test_servo_short_enums ${TEST_SERVO_SOURCES} ${DRIVER_SOURCES})
    target_include_directories(test_servo_short_enums PRIVATE
        Lib/STS_Servo/Inc
        Tests
        Tests/Unity
        App/Inc
    )
    target_compile_definitions(test_servo_short_enums PRIVATE UNIT_TESTING)
    target_compile_options(test_servo_short_enums PRIVATE -fshort-enums)
    add_test(NAME ServoTestsShortEnums COMMAND test_servo_short_enums)

    # ---  Ring Buffer Test Executable ---
    add_executable(test_ring_buffer ${TEST_RING_BUFFER_SOURCES})
    target_include_directories(test_ring_buffer PRIVATE
        Lib/STS_Servo/Inc
        Tests
        Tests/Unity
    )
    add_test(NAME RingBufferTests COMMAND test_ring_buffer)

    # ---  Circular DMA Sampler Test Executable ---
    add_executable(test_dma_sampler ${TEST_DMA_SAMPLER_SOURCES})
    target_include_directories(test_dma_sampler PRIVATE
        Lib/STS_Servo/Inc
        Tests
        Tests/Unity
    )
    add_test(NAME DmaSamplerTests COMMAND test_dma_sampler)

    # ---  Hardware Suite Run Accounting Test Executable ---
    add_executable(test_hw_report ${TEST_HW_REPORT_SOURCES})
    target_include_directories(test_hw_report PRIVATE
        Hardware_Tests
        Lib/STS_Servo/Inc
        Tests
        Tests/Unity
    )
    add_test(NAME HwReportTests COMMAND test_hw_report)

    # ---  Scripted Transport Failure Check: both tests must fail through the default handler ---
    add_executable(test_script_fail ${TEST_SCRIPT_FAIL_SOURCES} ${DRIVER_SOURCES})
    target_include_directories(test_script_fail PRIVATE
        Lib/STS_Servo/Inc
        Tests
        Tests/Unity
    )
    add_test(NAME ScriptFailTests COMMAND test_script_fail)

    # ---  Application Start-up Test Executable: Tests/app_stubs shadows main.h and SEGGER_RTT.h ---
    add_executable(test_app ${TEST_APP_SOURCES} ${DRIVER_SOURCES})
    target_include_directories(test_app PRIVATE
        Tests/app_stubs
        Lib/STS_Servo/Inc
        Lib/STS_Servo/Ports
        Hardware_Tests
        App/Inc
        Tests
        Tests/Unity
    )
    add_test(NAME AppTests COMMAND test_app)
    set_tests_properties(ScriptFailTests PROPERTIES PASS_REGULAR_EXPRESSION
        "test_Default_Handler_Fails_The_Test:FAIL[^\r\n]*transmit cap exceeded.*test_Null_Hook_Falls_Back_To_Default_Handler:FAIL[^\r\n]*transmit cap exceeded.*-[\r\n]+2 Tests 2 Failures 0 Ignored")

    # Every test target gets the strict warning set; Unity is third-party and is built without warnings.
    set(HOST_TEST_TARGETS test_protocol test_servo test_servo_short_enums test_ring_buffer test_dma_sampler
                          test_hw_report test_script_fail test_app)
    set_source_files_properties(Tests/Unity/unity.c PROPERTIES COMPILE_OPTIONS "-w")
    foreach(test_target ${HOST_TEST_TARGETS})
        target_compile_options(${test_target} PRIVATE ${STS_STRICT_WARNINGS})
        if(STS_SANITIZE)
            target_compile_options(${test_target} PRIVATE
                -fsanitize=address,undefined -fno-sanitize-recover=all -fno-omit-frame-pointer)
            target_link_options(${test_target} PRIVATE -fsanitize=address,undefined)
        endif()
        if(STS_COVERAGE)
            target_compile_options(${test_target} PRIVATE --coverage -O0)
            target_link_options(${test_target} PRIVATE --coverage)
        endif()
    endforeach()

    # A hung test fails the run instead of stalling it; each suite takes well under a second.
    set_tests_properties(ProtocolTests ServoTests ServoTestsShortEnums RingBufferTests DmaSamplerTests HwReportTests
                         ScriptFailTests AppTests
                         PROPERTIES TIMEOUT 10)

    # --- Doxygen Section ---
    find_package(Doxygen)
    if(DOXYGEN_FOUND)
        set(DOXYGEN_PROJECT_NAME "Feetech STS Driver")
        set(DOXYGEN_GENERATE_LATEX NO)
        set(DOXYGEN_RECURSIVE YES)
        set(DOXYGEN_USE_MDFILE_AS_MAINPAGE "${CMAKE_CURRENT_SOURCE_DIR}/README.md")
        set(DOXYGEN_EXCLUDE_PATTERNS 
            "*/Drivers/*" "*/cmake/*" "*/build/*" "*/Tests/*"
        )
        set(DOC_INPUT 
            "${CMAKE_CURRENT_SOURCE_DIR}/README.md"
            "${CMAKE_CURRENT_SOURCE_DIR}/docs/ring-buffer.md"
            "${CMAKE_CURRENT_SOURCE_DIR}/Lib" 
            "${CMAKE_CURRENT_SOURCE_DIR}/App"
        )
        doxygen_add_docs(docs ${DOC_INPUT}
            COMMENT "Generating API documentation..."
        )
    endif()
endif()




