cmake_minimum_required(VERSION 3.24)

project(gta6_sim
    VERSION 0.1.0
    DESCRIPTION "GTA VI standalone driving simulation & G920 FFB mod"
    LANGUAGES C CXX
)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(GTA6SIM_BUILD_TESTS "Build Catch2 unit tests" ON)
option(GTA6SIM_BUILD_PLUGIN "Build Windows VISE ASI plugin (Windows only)" OFF)

add_library(gta6sim_core STATIC
    src/config/toml_parser.cpp
    src/config/config_store.cpp
    src/sim_core/tire_brush.cpp
    src/sim_core/tire_pacejka.cpp
    src/sim_core/gearbox_fsm.cpp
    src/sim_core/drivetrain.cpp
    src/sim_core/vehicle_solver.cpp
    src/ffb_core/wheelcheck_lut.cpp
    src/ffb_core/ffb_processor.cpp
    src/input/g920_calibration.cpp
    src/input/mock_wheel/mock_wheel_backend.cpp
    src/camera_core/camera_controller.cpp
    src/hud_model/hud_builder.cpp
    src/runtime/sim_controller.cpp
    src/adapter/mock/mock_game_adapter.cpp
)

target_include_directories(gta6sim_core
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/src
)

target_compile_features(gta6sim_core PUBLIC cxx_std_20)

target_compile_options(gta6sim_core
    PRIVATE
        $<$<CXX_COMPILER_ID:GNU,Clang,AppleClang>:-Wall -Wextra -Wpedantic -Werror>
        $<$<CXX_COMPILER_ID:MSVC>:/W4 /WX /wd4324>
)

add_executable(sim_runner
    tools/sim_runner.cpp
)

target_link_libraries(sim_runner
    PRIVATE
        gta6sim_core
)

target_compile_options(sim_runner
    PRIVATE
        $<$<CXX_COMPILER_ID:GNU,Clang,AppleClang>:-Wall -Wextra -Wpedantic -Werror>
        $<$<CXX_COMPILER_ID:MSVC>:/W4 /WX /wd4324>
)

if(GTA6SIM_BUILD_PLUGIN)
    if(NOT WIN32)
        message(FATAL_ERROR "GTA6SIM_BUILD_PLUGIN=ON is only supported on Windows targets.")
    endif()
    set(VISE_INCLUDE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/third_party/vise/include")
    if(NOT EXISTS "${VISE_INCLUDE_DIR}/vise.h")
        message(FATAL_ERROR
            "Missing VISE SDK header '${VISE_INCLUDE_DIR}/vise.h'. "
            "See third_party/vise/README.md for Windows VISE SDK placement instructions.")
    endif()

    add_library(gta6_sim SHARED
        src/plugin_main.cpp
        src/adapter/vise/vise_game_adapter.cpp
        src/adapter/vise/vise_overlay_ui.cpp
        src/audio/tire_audio_synth.cpp
        src/input/dinput8/dinput8_g920_backend.cpp
    )

    set_target_properties(gta6_sim PROPERTIES
        PREFIX ""
        SUFFIX ".asi"
    )

    target_include_directories(gta6_sim
        PRIVATE
            ${CMAKE_CURRENT_SOURCE_DIR}/src
    )

    target_include_directories(gta6_sim
        SYSTEM PRIVATE
            ${VISE_INCLUDE_DIR}
    )

    target_link_libraries(gta6_sim
        PRIVATE
            gta6sim_core
            dxguid
            winmm
            user32
    )

    target_compile_options(gta6_sim
        PRIVATE
            $<$<CXX_COMPILER_ID:GNU,Clang,AppleClang>:-Wall -Wextra -Wpedantic -Werror>
            $<$<CXX_COMPILER_ID:MSVC>:/W4 /WX /wd4324>
    )
endif()

if(GTA6SIM_BUILD_TESTS)
    include(CTest)
    find_package(Catch2 3 REQUIRED)
    include(Catch)

    add_executable(gta6sim_tests
        tests/test_math.cpp
        tests/test_config.cpp
        tests/test_sim_core.cpp
        tests/test_milestone2.cpp
    )

    target_link_libraries(gta6sim_tests
        PRIVATE
            gta6sim_core
            Catch2::Catch2WithMain
    )

    target_compile_definitions(gta6sim_tests
        PRIVATE
            GTA6SIM_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}"
    )

    target_compile_options(gta6sim_tests
        PRIVATE
            $<$<CXX_COMPILER_ID:GNU,Clang,AppleClang>:-Wall -Wextra -Wpedantic -Werror>
            $<$<CXX_COMPILER_ID:MSVC>:/W4 /WX /wd4324>
    )

    catch_discover_tests(gta6sim_tests)
endif()
