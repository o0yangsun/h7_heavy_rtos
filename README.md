# H7 Heavy RTOS 双板工程

## 在 CLion 中构建

1. 选择 **File → Open**，打开包含本文件的 `2027_H7heavy_rtos` 根目录。若已经打开旧工程，从 **Tools → CMake** 重新加载工程。
2. 等待 CMake 配置完成，在 CMake 工具窗口找到下表中的目标。选中对应的目标执行 **Build**。选 `all` 会同时构建两板。
3. 按目标名和子目录区分产物。下表以默认 Debug 目录为例，同目录还有各自的 `.hex`、`.bin` 和 `.map`。

| 板子 | 根工程构建目标 | 默认 ELF 路径 |
|---|---|---|
| 底盘下板 | `H7_chassis.elf` | `cmake-build-debug/Chassis/H7_chassis.elf` |
| 云台上板 | `H7_gimbal.elf` | `cmake-build-debug/Gimbal/H7_gimbal.elf` |

只开发一块板时，也可以直接打开 `Chassis/` 或 `Gimbal/`。每个单板工程仍只有原来的 `H7_heavy_rtos.elf` 目标，产物在本板的构建目录。请保留整个仓库，两个入口都依赖同级的 `Common/` 和 `cmake/`。原有的单板 `build.bat` 仍使用本机安装路径，输出到该板的 `build/`。

根目录、Chassis 和 Gimbal 是三个独立的 CMake 入口。各自使用默认构建目录即可。若手动指定构建目录，请为三个入口分配不同的路径。旧缓存仍引用 `USER/` 或旧目标时，在 CLion 中执行 **Tools → CMake → Reset Cache and Reload Project**。

## 工具链与命令行

使用 CMake 3.22 或更新版本。CLion 的 MinGW Make 和 Ninja 都可以驱动构建。实际编译由 ARM GNU 工具链完成。确保 `arm-none-eabi-gcc`、`arm-none-eabi-g++` 和 `arm-none-eabi-objcopy` 在 PATH 中。找不到工具链时，在 CLion 的 CMake options 中指定安装目录，例如 `-DARM_GCC_BIN=C:/ST/STM32CubeCLT_1.21.0/GNU-tools-for-STM32/bin`，然后重置 CMake 缓存并重新加载。

在仓库根目录使用 Ninja 时，可分别执行以下两条构建命令。首次使用先运行第一行配置命令。

```powershell
cmake -S . -B build/dual -G Ninja -DCMAKE_BUILD_TYPE=Debug
cmake --build build/dual --target H7_chassis.elf
cmake --build build/dual --target H7_gimbal.elf
```

## 源码归属

- `Common/Algorithm`、`Common/Module`、`Common/Task` 替代原先两份 `USER/`。共享参数在 `Common/Task/Robot_Config/`。每个目标单独编译这些源文件，通过自己的 `BOARD_ROLE` 选择分支。修改共享代码后，需要分别重建受影响的固件。
- 各板保留自己的 Core、Drivers、Middlewares、USB_DEVICE、启动文件、链接脚本和 CubeMX 配置。历史目录 `Chassis/Task/`、`Gimbal/APP/`、`Gimbal/Bsp/` 未参与构建。
- `cmake/arm-gcc.cmake` 选择工具链，`cmake/firmware.cmake` 统一维护编译和链接选项。单板的 `CMakeLists_template.txt` 与其 `CMakeLists.txt` 保持一致，修改入口时同步更新。
- 本次迁移面向 CLion/CMake。旧 STM32CubeIDE 的 `.cproject` 仍引用原先的 USER 路径。调试和烧录另需选择对应板子的 OpenOCD 配置，编译本身不连接硬件。
