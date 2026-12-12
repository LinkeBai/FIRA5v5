# FIRA 5v5 · 半自主机器人足球 | 河海溯澜队 · 2026 中国机器人大赛三等奖

从 [策略模块](src/strategy) 开始阅读。球路预测见 [BallPrediction.cpp](src/strategy/BallPrediction.cpp)，队形管理见 [FormationManager.cpp](src/strategy/FormationManager.cpp)，守门决策见 [Goalkeeper.cpp](src/strategy/Goalkeeper.cpp)。

本项目基于 C++17。两个赛项共用部分框架，当前仓库保留该赛项本地版本的源码、测试代码及工具。

## Windows 构建

安装 Visual Studio 2022 的 C++ 桌面开发工具和 CMake，在仓库根目录构建基础核心库。

```powershell
cmake -S . -B build -A x64 -DENABLE_STRATEGY=OFF -DENABLE_HAL_SIM=OFF -DENABLE_VISION=OFF -DENABLE_HAL_WIN=OFF -DENABLE_QT_UI=OFF -DENABLE_AI=OFF
cmake --build build --config Release
```

策略和仿真模块依赖视觉模块，需同时设置 ENABLE_VISION=ON、ENABLE_STRATEGY=ON、ENABLE_HAL_SIM=ON 并指定 OpenCV_DIR。完整桌面程序还需 Qt 6、OpenCV 和对应硬件 SDK。配置时指定 CMAKE_PREFIX_PATH 和 OpenCV_DIR，按需启用视觉、Qt 和 Windows 硬件模块。厂商驱动、DLL、现场日志和私人配置未随源码分发。实车使用前需重新标定。

[另一个赛项](https://github.com/LinkeBai/FIRA13-7) · [MIT License](LICENSE)
