# USB340 32位桥接进程 — 独立小工程（必须与主工程分开构建，因为架构不同）
#
# 构建（在仓库根目录执行）：
#   cmake -B build_bridge -S src/hal/win/bridge -A Win32
#   cmake --build build_bridge --config Release
# 然后把 build_bridge/Release/usb340_bridge.exe 和 32 位的 USB340HID61.dll
# 一起放到主程序 exe 所在目录。
cmake_minimum_required(VERSION 3.16)
project(usb340_bridge LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(MSVC)
    add_compile_options(/utf-8)   # 源码是 UTF-8（中文注释），与主工程一致
    # 静态 CRT：目标机（比赛现场）不一定装了 x86 版 VC++ 运行库，
    # 静态链接后单个 exe 拷过去就能跑
    set(CMAKE_MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>")
endif()

if(NOT CMAKE_SIZEOF_VOID_P EQUAL 4)
    message(FATAL_ERROR "usb340_bridge 必须按 32 位构建（USB340HID61.dll 是 PE32），"
                        "请加 -A Win32 重新配置")
endif()

add_executable(usb340_bridge usb340_bridge_main.cpp)
