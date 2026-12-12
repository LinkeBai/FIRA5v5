cmake_minimum_required(VERSION 3.16)
project(FIRA5V5 VERSION 2.0.0 LANGUAGES CXX)

set(CMAKE_PREFIX_PATH "C:/Qt/6.8.0/msvc2022_64"
    CACHE PATH "Qt6 install prefix")
set(OpenCV_DIR "$ENV{OpenCV_DIR}"
    CACHE PATH "OpenCV config directory")

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_definitions(_USE_MATH_DEFINES)

if(MSVC)
    add_compile_options(/utf-8)
    # /RTC1（Debug 运行时检查）与 /O2 互斥。从全局 Debug 标志里去掉，
    # 这样下面才能给视觉热点单独开优化；其余模块仍是 /Od 可正常调试。
    string(REPLACE "/RTC1" "" CMAKE_CXX_FLAGS_DEBUG "${CMAKE_CXX_FLAGS_DEBUG}")
endif()

option(ENABLE_TESTS      "" OFF)
option(ENABLE_VISION     "" OFF)
option(ENABLE_STRATEGY   "" OFF)
option(ENABLE_HAL_SIM    "" OFF)
option(ENABLE_HAL_WIN    "" OFF)
option(ENABLE_QT_UI      "" OFF)
option(ENABLE_AI         "" OFF)

add_library(fira_core STATIC
    src/core/Types.hpp
    src/core/Geometry.hpp
    src/core/Geometry.cpp
    src/core/Log.hpp
    src/core/Log.cpp)
target_include_directories(fira_core PUBLIC ${CMAKE_SOURCE_DIR}/src)

if(ENABLE_VISION)
    find_package(OpenCV REQUIRED COMPONENTS core imgproc)
    if(OpenCV_VERSION VERSION_LESS 5.0)
        find_package(OpenCV REQUIRED COMPONENTS calib3d)
    endif()
    add_library(fira_vision STATIC
        src/vision/VisionEngine.hpp src/vision/VisionEngine.cpp
        src/vision/Calibration.hpp  src/vision/Calibration.cpp)
    target_include_directories(fira_vision PUBLIC ${CMAKE_SOURCE_DIR}/src)
    target_link_libraries(fira_vision PUBLIC fira_core ${OpenCV_LIBS})
    # 视觉是逐像素热点（每帧 230 万像素）。Debug 下 /Od 会慢一个数量级，
    # 单独给它开 /O2，让 Debug 构建也能实时跑；其余模块保持可调试。
    if(MSVC)
        target_compile_options(fira_vision PRIVATE $<$<CONFIG:Debug>:/O2>)
    endif()

    if(ENABLE_STRATEGY)
        add_library(fira_strategy STATIC
            src/strategy/StrategyCommon.hpp
            src/strategy/StrategyEngine.hpp    src/strategy/StrategyEngine.cpp
            src/strategy/MotionControl.hpp     src/strategy/MotionControl.cpp
            src/strategy/ZoneClassifier.hpp    src/strategy/ZoneClassifier.cpp
            src/strategy/FormationManager.hpp  src/strategy/FormationManager.cpp
            src/strategy/RoleAllocator.hpp     src/strategy/RoleAllocator.cpp
            src/strategy/PerformanceTables.hpp src/strategy/PerformanceTables.cpp
            src/strategy/Shooting.hpp          src/strategy/Shooting.cpp
            src/strategy/Goalkeeper.hpp        src/strategy/Goalkeeper.cpp
            src/strategy/Avoidance.hpp         src/strategy/Avoidance.cpp
            src/strategy/SetPieces.hpp         src/strategy/SetPieces.cpp
            src/strategy/BallPrediction.hpp    src/strategy/BallPrediction.cpp
            src/strategy/PenaltyAreaGuard.hpp  src/strategy/PenaltyAreaGuard.cpp
            src/strategy/RoleExecutor.hpp      src/strategy/RoleExecutor.cpp
            src/strategy/Tunables.hpp          src/strategy/Tunables.cpp
            src/strategy/OpponentModel.hpp     src/strategy/OpponentModel.cpp
            src/strategy/StrategyContext.hpp   src/strategy/StrategyContext.cpp)
        target_include_directories(fira_strategy PUBLIC ${CMAKE_SOURCE_DIR}/src)
        target_link_libraries(fira_strategy PUBLIC fira_core)
        option(FIRA_STRATEGY_BUILD_WORKAROUND "Disable legacy 5v5 optimizer for diagnostic builds" OFF)
        if(MSVC AND FIRA_STRATEGY_BUILD_WORKAROUND)
            # Diagnostic build workaround for MSVC 14.44 pathological optimization.
            # Does not affect the separate fira_std13 or fira_vision targets.
            target_compile_options(fira_strategy PRIVATE /Od /Ob0)
        endif()
    endif()

    if(ENABLE_HAL_SIM)
        add_library(fira_hal_sim STATIC
            src/hal/Interfaces.hpp
            src/hal/sim/SimCamera.hpp    src/hal/sim/SimCamera.cpp
            src/hal/sim/SimTransmitter.hpp src/hal/sim/SimTransmitter.cpp)
        target_include_directories(fira_hal_sim PUBLIC ${CMAKE_SOURCE_DIR}/src)
        target_link_libraries(fira_hal_sim PUBLIC fira_core ${OpenCV_LIBS})
    endif()

    if(ENABLE_HAL_WIN AND WIN32)
        if(NOT GALAXY_SDK_ROOT)
            if(DEFINED ENV{GALAXY_SDK_ROOT})
                set(GALAXY_SDK_ROOT "$ENV{GALAXY_SDK_ROOT}")
            else()
                foreach(_cand "D:/GalaxySDK" "C:/Program Files/Daheng Imaging/GalaxySDK")
                    if(EXISTS "${_cand}/Development/VC SDK/inc/GxIAPI.h")
                        set(GALAXY_SDK_ROOT "${_cand}")
                        break()
                    endif()
                endforeach()
            endif()
        endif()
        set(_hal_win_sources
            src/hal/Interfaces.hpp
            src/hal/win/USB340Transmitter.hpp src/hal/win/USB340Transmitter.cpp
            src/hal/win/USB340BridgeTransmitter.hpp src/hal/win/USB340BridgeTransmitter.cpp)
        if(GALAXY_SDK_ROOT AND EXISTS "${GALAXY_SDK_ROOT}/Development/VC SDK/inc/GxIAPI.h")
            list(APPEND _hal_win_sources src/hal/win/DahengCamera.hpp src/hal/win/DahengCamera.cpp)
        endif()
        add_library(fira_hal_win STATIC ${_hal_win_sources})
        target_include_directories(fira_hal_win PUBLIC ${CMAKE_SOURCE_DIR}/src)
        target_link_libraries(fira_hal_win PUBLIC fira_core ${OpenCV_LIBS})
        if(EXISTS "${GALAXY_SDK_ROOT}/Development/VC SDK/inc/GxIAPI.h")
            target_include_directories(fira_hal_win PRIVATE "${GALAXY_SDK_ROOT}/Development/VC SDK/inc")
            target_link_libraries(fira_hal_win PUBLIC "${GALAXY_SDK_ROOT}/Development/VC SDK/lib/x64/GxIAPI.lib")
        endif()
    endif()
endif()

if(ENABLE_VISION)
    # 视觉离线基准(2026-07-27 提帧率): 真实帧×N 跑 process, FIRA_VISPERF 分段定位热点
    add_executable(vis_bench tests/vis_bench/vis_bench.cpp)
    target_include_directories(vis_bench PRIVATE ${CMAKE_SOURCE_DIR}/src)
    target_link_libraries(vis_bench PRIVATE fira_core fira_vision ${OpenCV_LIBS})
endif()

if(ENABLE_VISION AND ENABLE_STRATEGY AND ENABLE_HAL_SIM)
    # 对打仿真器(2026-07-23 正式入构建: 此前手工编译无目标, r66 起战役重编走这里)。
    # 产物名 match_sim_l2b: 不覆盖历史 match_sim_l2.exe(联赛档案的行为锚), 战役用
    # FIRA_SIM_EXE 显式指向。链 fira_strategy = 与真机同一策略库(含动态防守包门控)。
    add_executable(match_sim_l2b
        tests/match_sim/match_sim.cpp
        tests/frame_diff/oldref_frame.cpp
        tests/frame_diff/oldsrc/DecisionMakingx.cpp
        tests/frame_diff/oldsrc/Geometry.cpp)
    target_include_directories(match_sim_l2b PRIVATE
        ${CMAKE_SOURCE_DIR}/src ${CMAKE_SOURCE_DIR}/tests/frame_diff)
    target_link_libraries(match_sim_l2b PRIVATE fira_core fira_strategy)
    add_custom_command(TARGET match_sim_l2b POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
            "$<TARGET_FILE:match_sim_l2b>"
            "${CMAKE_SOURCE_DIR}/tests/match_sim/match_sim_l2b.exe")

    # 金标差分工装(2026-07-23 入构建): 新策略引擎 vs 逐字旧参照, 同 exe 逐帧对比
    add_executable(frame_diff_t
        tests/frame_diff/frame_diff.cpp
        tests/frame_diff/oldref_frame.cpp
        tests/frame_diff/oldsrc/DecisionMakingx.cpp
        tests/frame_diff/oldsrc/Geometry.cpp)
    target_include_directories(frame_diff_t PRIVATE
        ${CMAKE_SOURCE_DIR}/src ${CMAKE_SOURCE_DIR}/tests/frame_diff)
    target_link_libraries(frame_diff_t PRIVATE fira_core fira_strategy)

    add_executable(FIRA5V5_headless src/main.cpp)
    target_include_directories(FIRA5V5_headless PRIVATE ${CMAKE_SOURCE_DIR}/src)
    target_link_libraries(FIRA5V5_headless PRIVATE fira_core fira_vision fira_strategy fira_hal_sim ${OpenCV_LIBS})
endif()

if(ENABLE_QT_UI)
    find_package(Qt6 COMPONENTS Core Widgets Gui Network REQUIRED)
    add_executable(std13_tuning_test tests/std13_golden/tuning_ui_test.cpp
        src/ui/TuningTrialsWidget.cpp src/ui/TuningTrialsWidget.hpp)
    set_target_properties(std13_tuning_test PROPERTIES AUTOMOC ON)
    target_include_directories(std13_tuning_test PRIVATE ${CMAKE_SOURCE_DIR}/src)
    target_link_libraries(std13_tuning_test PRIVATE fira_core Qt6::Core Qt6::Widgets Qt6::Gui)
    add_executable(FIRA5V5 WIN32
        src/qt_main.cpp
        src/ui/MainWindow.hpp       src/ui/MainWindow.cpp
        src/ui/CameraCalibWidget.hpp src/ui/CameraCalibWidget.cpp
        src/ui/ColorTunerWidget.hpp  src/ui/ColorTunerWidget.cpp
        src/ui/HsiColorWidgets.hpp   src/ui/HsiColorWidgets.cpp
        src/ui/ZoomSampleWidget.hpp  src/ui/ZoomSampleWidget.cpp
        src/ui/GameControlWidget.hpp src/ui/GameControlWidget.cpp
        src/ui/Std13Widget.hpp       src/ui/Std13Widget.cpp
        src/ui/TuningTrialsWidget.hpp src/ui/TuningTrialsWidget.cpp
        src/ui/FieldViewWidget.hpp   src/ui/FieldViewWidget.cpp
        src/ui/AIPanelWidget.hpp     src/ui/AIPanelWidget.cpp
        src/ui/DiagnosticsPanel.hpp  src/ui/DiagnosticsPanel.cpp)
    set_target_properties(FIRA5V5 PROPERTIES AUTOMOC ON AUTORCC ON AUTOUIC ON)
    target_include_directories(FIRA5V5 PRIVATE ${CMAKE_SOURCE_DIR}/src)
    # fira_ai: 「比赛数据输出」勾选框 → DataRecorder 逐帧录 match_record.jsonl
    # Qt6::Network: AI 分析页调大模型 API(诊断快照+日志一键分析)
    target_link_libraries(FIRA5V5 PRIVATE fira_core fira_vision fira_strategy fira_hal_sim fira_ai Qt6::Core Qt6::Widgets Qt6::Gui Qt6::Network)
    # 13取7 标准动作: 旧 MFC 工程决策代码(桩掉 MFC)+适配层, 见 src/std13/
    add_library(fira_std13 STATIC
        src/std13/Std13Runner.hpp src/std13/Std13Runner.cpp
        src/std13/legacy/DecisionMakingx.cpp src/std13/legacy/Geometry.cpp)
    target_include_directories(fira_std13 PUBLIC ${CMAKE_SOURCE_DIR}/src)
    target_include_directories(fira_std13 PRIVATE ${CMAKE_SOURCE_DIR}/src/std13/legacy)
    target_link_libraries(fira_std13 PUBLIC fira_core)
    if(MSVC)
        # 旧代码: 大量 sprintf/未用变量/double→int 告警, 不改旧代码逐字沿用, 压掉
        target_compile_options(fira_std13 PRIVATE /W0 /permissive)
        target_compile_definitions(fira_std13 PRIVATE _CRT_SECURE_NO_WARNINGS)
    endif()
    target_link_libraries(FIRA5V5 PRIVATE fira_std13)
    # 适配层闭环仿真: 验证视觉坐标/朝向转换(std13_sim 60 15 [右半场1])
    add_executable(std13_sim tests/std13_sim/std13_sim.cpp)
    target_link_libraries(std13_sim PRIVATE fira_std13)

    # Frozen external original is built independently; do not link fira_std13 into it.
    find_package(Python3 COMPONENTS Interpreter REQUIRED)
    set(STD13_REFERENCE_DIR "${CMAKE_BINARY_DIR}/std13_reference")
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
        "${CMAKE_SOURCE_DIR}/tests/std13_golden/prepare_reference.py"
        "${CMAKE_SOURCE_DIR}/tests/std13_golden/golden_manifest.json"
        "${CMAKE_SOURCE_DIR}/tests/std13_golden/golden.txt.gz")
    execute_process(COMMAND "${Python3_EXECUTABLE}"
        "${CMAKE_SOURCE_DIR}/tests/std13_golden/prepare_reference.py" "${STD13_REFERENCE_DIR}"
        COMMAND_ERROR_IS_FATAL ANY)
    add_executable(std13_reference tests/std13_golden/reference_main.cpp
        "${STD13_REFERENCE_DIR}/DecisionMakingx.cpp" "${STD13_REFERENCE_DIR}/Geometry.cpp")
    target_include_directories(std13_reference PRIVATE "${STD13_REFERENCE_DIR}")
    target_compile_options(std13_reference PRIVATE /W0 /permissive)
    target_compile_definitions(std13_reference PRIVATE _CRT_SECURE_NO_WARNINGS)
    add_executable(std13_port_test tests/std13_golden/port_test.cpp)
    target_link_libraries(std13_port_test PRIVATE fira_std13)
    add_executable(std13_corner_test tests/std13_golden/corner_test.cpp)
    add_executable(std13_replay_audit tools/std13_replay_audit.cpp)
    target_link_libraries(std13_replay_audit PRIVATE fira_std13)
    # Independently compile the SHA256-verified 14:42 snapshot, without fira_std13.
    set(STD13_1425_DIR "${CMAKE_BINARY_DIR}/std13_baseline1425")
    file(MAKE_DIRECTORY "${STD13_1425_DIR}")
    configure_file(std13_runs/corner_shot_20261004/before_DecisionMakingx.cpp "${STD13_1425_DIR}/DecisionMakingx.cpp" COPYONLY)
    configure_file(std13_runs/corner_shot_20261004/before_DecisionMakingx.h "${STD13_1425_DIR}/DecisionMakingx.h" COPYONLY)
    add_executable(std13_baseline1425_reference tests/std13_golden/reference_main.cpp "${STD13_1425_DIR}/DecisionMakingx.cpp" "${STD13_REFERENCE_DIR}/Geometry.cpp")
    target_include_directories(std13_baseline1425_reference PRIVATE "${STD13_1425_DIR}" src/std13/legacy)
    target_compile_options(std13_baseline1425_reference PRIVATE /W0 /permissive)
    target_compile_definitions(std13_baseline1425_reference PRIVATE _CRT_SECURE_NO_WARNINGS)
    set(STD13_1442_DIR "${CMAKE_BINARY_DIR}/std13_baseline1442")
    file(MAKE_DIRECTORY "${STD13_1442_DIR}")
    configure_file(std13_runs/rolling_shot_20261004/before_DecisionMakingx.cpp
        "${STD13_1442_DIR}/DecisionMakingx.cpp" COPYONLY)
    configure_file(std13_runs/rolling_shot_20261004/before_DecisionMakingx.h
        "${STD13_1442_DIR}/DecisionMakingx.h" COPYONLY)
    add_executable(std13_baseline1442_reference tests/std13_golden/reference_main.cpp
        "${STD13_1442_DIR}/DecisionMakingx.cpp" "${STD13_REFERENCE_DIR}/Geometry.cpp")
    target_include_directories(std13_baseline1442_reference PRIVATE "${STD13_1442_DIR}" src/std13/legacy)
    target_compile_options(std13_baseline1442_reference PRIVATE /W0 /permissive)
    target_compile_definitions(std13_baseline1442_reference PRIVATE _CRT_SECURE_NO_WARNINGS)
    target_include_directories(std13_corner_test PRIVATE src/std13/legacy)
    target_link_libraries(std13_corner_test PRIVATE fira_std13)
    add_executable(std13_reference_sim tests/std13_sim/std13_sim.cpp
        "${STD13_REFERENCE_DIR}/DecisionMakingx.cpp" "${STD13_REFERENCE_DIR}/Geometry.cpp")
    target_include_directories(std13_reference_sim PRIVATE src tests/std13_golden "${STD13_REFERENCE_DIR}")
    target_compile_options(std13_reference_sim PRIVATE /W0 /permissive)
    target_compile_definitions(std13_reference_sim PRIVATE STD13_FROZEN_REFERENCE _CRT_SECURE_NO_WARNINGS)
    enable_testing()
    add_test(NAME std13_baseline1425_reference COMMAND std13_baseline1425_reference "${CMAKE_BINARY_DIR}/std13_baseline1425_golden.txt")
    set_tests_properties(std13_baseline1425_reference PROPERTIES FIXTURES_SETUP std13_1425)
    add_test(NAME std13_baseline1425_full_golden COMMAND std13_port_test "${CMAKE_BINARY_DIR}/std13_baseline1425_golden.txt" baseline1425)
    set_tests_properties(std13_baseline1425_full_golden PROPERTIES FIXTURES_REQUIRED std13_1425)
    add_test(NAME std13_baseline1442_reference COMMAND std13_baseline1442_reference "${CMAKE_BINARY_DIR}/std13_baseline1442_golden.txt")
    set_tests_properties(std13_baseline1442_reference PROPERTIES FIXTURES_SETUP std13_1442)
    add_test(NAME std13_baseline1442_full_golden COMMAND std13_port_test "${CMAKE_BINARY_DIR}/std13_baseline1442_golden.txt" baseline1442)
    set_tests_properties(std13_baseline1442_full_golden PROPERTIES FIXTURES_REQUIRED std13_1442)
    add_test(NAME std13_corner_units COMMAND std13_corner_test)
    add_test(NAME std13_port_source_identity COMMAND "${Python3_EXECUTABLE}" "${CMAKE_SOURCE_DIR}/tests/std13_golden/verify_source.py")
    add_test(NAME std13_port_units COMMAND std13_port_test)
    add_test(NAME std13_golden_reference COMMAND std13_reference "${CMAKE_BINARY_DIR}/std13_golden.txt")
    set_tests_properties(std13_golden_reference PROPERTIES FIXTURES_SETUP std13_golden)
    add_test(NAME std13_reference_matches_frozen COMMAND "${CMAKE_COMMAND}" -E compare_files
        "${CMAKE_BINARY_DIR}/std13_golden.txt" "${STD13_REFERENCE_DIR}/frozen_golden.txt")
    set_tests_properties(std13_reference_matches_frozen PROPERTIES FIXTURES_REQUIRED std13_golden)
    add_test(NAME std13_port_golden COMMAND std13_port_test "${STD13_REFERENCE_DIR}/frozen_golden.txt")
    set_tests_properties(std13_port_golden PROPERTIES FIXTURES_REQUIRED std13_golden)
    add_test(NAME std13_golden_detects_heading_regression COMMAND std13_port_test "${STD13_REFERENCE_DIR}/frozen_golden.txt" mutate)
    set_tests_properties(std13_golden_detects_heading_regression PROPERTIES FIXTURES_REQUIRED std13_golden WILL_FAIL TRUE)
    # 真实硬件驱动（大恒相机 + USB340 桥接发射器）——qt_main.cpp 按宏选择
    if(ENABLE_HAL_WIN AND WIN32)
        target_link_libraries(FIRA5V5 PRIVATE fira_hal_win)
        target_compile_definitions(FIRA5V5 PRIVATE FIRA_HAS_HAL_WIN)
        if(EXISTS "${GALAXY_SDK_ROOT}/Development/VC SDK/inc/GxIAPI.h")
            target_compile_definitions(FIRA5V5 PRIVATE FIRA_HAS_DAHENG)
        endif()
    endif()

    # 构建后部署 Qt6 运行时到 exe 目录 —— 免配系统 PATH
    # windeployqt 一次性搞定 DLL + platforms 插件 + 资源，比手写复制列表更可靠
    find_program(WINDEPLOYQT windeployqt HINTS "C:/Qt/6.8.0/msvc2022_64/bin")
    if(WINDEPLOYQT)
        # --compiler-runtime: 连 VC++ 运行库(vcruntime/msvcp)一起打包 → Release
        # 文件夹整体拷给没装过 VC 运行库的电脑也能直接双击(此前 --no-compiler-runtime
        # 在裸机上报"找不到 VCRUNTIME140.dll")。
        add_custom_command(TARGET FIRA5V5 POST_BUILD
            COMMAND ${WINDEPLOYQT} --no-translations --compiler-runtime
                    "$<TARGET_FILE:FIRA5V5>"
            COMMENT "Deploying Qt6 runtime via windeployqt")
    else()
        message(WARNING "windeployqt not found — Qt platform plugin may be missing at runtime")
    endif()

    add_custom_command(TARGET FIRA5V5 POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
            "${OpenCV_DIR}/x64/vc16/bin/opencv_world500d.dll"
            "${OpenCV_DIR}/x64/vc16/bin/opencv_world500.dll"
            "$<TARGET_FILE_DIR:FIRA5V5>")

    # VC++ 运行库随 exe 部署(本机 windeployqt 找不到 VS 目录, --compiler-runtime
    # 不生效; System32 里的即运行库本体)——Release 文件夹整体拷到没装过 VC 运行库
    # 的电脑也能直接双击。
    foreach(_crt vcruntime140.dll vcruntime140_1.dll msvcp140.dll
                 msvcp140_1.dll msvcp140_2.dll concrt140.dll)
        if(EXISTS "C:/Windows/System32/${_crt}")
            add_custom_command(TARGET FIRA5V5 POST_BUILD
                COMMAND ${CMAKE_COMMAND} -E copy_if_different
                    "C:/Windows/System32/${_crt}" "$<TARGET_FILE_DIR:FIRA5V5>")
        endif()
    endforeach()

    # 策略档案随 exe 部署，使「策略选择」板块的进化参数/自适应世界模型开箱即用
    # (否则从 build/Release 直接启动时找不到文件, 勾选会立即回退)。
    foreach(_cfgfile tunables.ini profile_turtle.ini)
        if(EXISTS "${CMAKE_SOURCE_DIR}/${_cfgfile}")
            add_custom_command(TARGET FIRA5V5 POST_BUILD
                COMMAND ${CMAKE_COMMAND} -E copy_if_different
                    "${CMAKE_SOURCE_DIR}/${_cfgfile}" "$<TARGET_FILE_DIR:FIRA5V5>")
        endif()
    endforeach()
    if(EXISTS "${CMAKE_SOURCE_DIR}/tests/match_sim/best_params.txt")
        add_custom_command(TARGET FIRA5V5 POST_BUILD
            COMMAND ${CMAKE_COMMAND} -E copy_if_different
                "${CMAKE_SOURCE_DIR}/tests/match_sim/best_params.txt" "$<TARGET_FILE_DIR:FIRA5V5>")
    endif()
    # The sole hardware runtime is build/Release; do not create parallel packages.
endif()

if(ENABLE_AI)
    add_library(fira_ai STATIC
        src/ai/AIClient.hpp            src/ai/AIClient.cpp
        src/ai/DataRecorder.hpp        src/ai/DataRecorder.cpp
        src/ai/ParameterOptimizer.hpp  src/ai/ParameterOptimizer.cpp
        src/ai/TacticalAdvisor.hpp     src/ai/TacticalAdvisor.cpp
        src/ai/CodeGenerator.hpp       src/ai/CodeGenerator.cpp)
    target_include_directories(fira_ai PUBLIC ${CMAKE_SOURCE_DIR}/src)
    target_link_libraries(fira_ai PUBLIC fira_core)
endif()

# ── 单元测试（Catch2）——2026-07-08 恢复：此块曾在一次重构中被误删 ──
if(ENABLE_TESTS)
    find_package(Catch2 3 QUIET)
    if(NOT Catch2_FOUND)
        include(FetchContent)
        FetchContent_Declare(Catch2
            GIT_REPOSITORY https://github.com/catchorg/Catch2.git
            GIT_TAG v3.5.0
        )
        FetchContent_MakeAvailable(Catch2)
    endif()
    add_executable(fira_tests
        tests/test_main.cpp
        tests/core/Vec2Test.cpp
        tests/core/GeometryTest.cpp
    )
    target_link_libraries(fira_tests PRIVATE fira_core Catch2::Catch2WithMain)
    # vision 侧测试依赖 OpenCV, 只在 ENABLE_VISION 下并入同一个 fira_tests
    #（此前 VisionEngineTest.cpp 未注册进任何目标, 属孤儿测试——2026-07-20 修复）
    if(ENABLE_VISION)
        target_sources(fira_tests PRIVATE
            tests/vision/VisionEngineTest.cpp
            tests/vision/CalibrationTest.cpp
        )
        target_link_libraries(fira_tests PRIVATE fira_vision)
    endif()
    include(CTest)
    add_test(NAME fira_tests COMMAND fira_tests)
endif()

message(STATUS "=== FIRA-5V5: Core ALWAYS, Vision ${ENABLE_VISION}, Strategy ${ENABLE_STRATEGY}, HAL-Sim ${ENABLE_HAL_SIM}, QtUI ${ENABLE_QT_UI}, AI ${ENABLE_AI}, Tests ${ENABLE_TESTS} ===")

# std13 ArcPlanner is header-only (DWA-regulated pure pursuit)

add_executable(std13_arc_contract tests/std13_sim/arc_contract.cpp)
target_include_directories(std13_arc_contract PRIVATE src)
target_compile_features(std13_arc_contract PRIVATE cxx_std_17)
