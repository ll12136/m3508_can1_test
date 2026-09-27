# STM32 整个工程一键配置

## 默认入口

1. 关闭 CLion。Ozone 可以保持当前调试会话，但默认配置不会操作该会话。
2. 在资源管理器打开工程根目录。
3. 双击 `STM32-Workflow.cmd`，不需要输入参数。
4. 等待窗口显示 `[5/5] Whole-project configuration verified.`。

默认 `Prepare` 会一次完成：

1. 检查 PowerShell 7、CMake、Ninja、Arm GCC、OpenOCD、Ozone 和 CLion；
2. 从唯一 `.ioc` 识别 STM32 型号和 OpenOCD target；
3. 执行 CMake configure/build，生成 `.elf`、`.bin` 和 `.map`；
4. 生成 CLion OpenOCD配置和项目运行配置；
5. 生成 Ozone Attach+Halt `.jdebug` 与 OpenOCD配置；
6. 静态验收产物、XML、端口、共享配置中的Watch和禁止自动运行约束。

成功标志是命令窗口依次显示 `[1/5]` 至 `[5/5]`，最后出现
`STM32 workflow static verification passed.`。默认模式不启动 OpenOCD、
Ozone或CLion，不连接硬件、不烧录、不运行。

失败时命令窗口会保留，直接查看最后一条错误。连接模式的运行日志位于
`ozone/runtime/`。

## 显式模式

在终端或命令提示符中给入口传入模式：

- 双击或传入 `Prepare`：配置、编译、生成CLion/Ozone配置并验收；
- 传入 `Ozone`：编译、启动 OpenOCD，并以 Attach + Halt 打开 Ozone；
- 传入 `OzoneDownload`：明确执行下载并复位，最终保持 Halt；
- 传入 `OzoneRun`：明确执行下载、复位并继续运行；
- 传入 `Clion`：生成 CLion OpenOCD 配置。

例如：

```powershell
pwsh.exe -NoLogo -NoProfile -File .\tools\Invoke-Stm32Workflow.ps1 `
  -ProjectDir . -Mode Ozone
```

涉及连接、烧录或运行前，必须断开机械动力电源或确认机构可靠架空。
`Ozone` 模式会依次完成：
脚本会依次完成：

1. 从唯一的 `.ioc` 识别 STM32 型号和 OpenOCD target；
2. 通过 CMake preset 编译工程；
3. 自动查找最新的项目 ELF；
4. 生成 `ozone/*.jdebug` 和 CMSIS-DAP OpenOCD 配置；
5. 启动 OpenOCD，并执行 `reset halt`；
6. 确认 GDB 端口可用后打开 Ozone；
7. 自动连接并添加 `arm_system`、`motor`、`stepper` 到 Watch。

成功标志：OpenOCD 日志出现 `accepting 'gdb' connection`，Ozone 日志出现
`OZONE_TARGET_CONNECTED` 和三个 `OZONE_WATCH_ADDED:*` 标记，CPU 保持 Halted。
日志位于 `ozone/runtime/`。

需要烧录但不运行时，显式使用 `STM32-Workflow.cmd OzoneDownload`；成功标志
是下载无报错、CPU为 `Halted`，生成的 `.jdebug` 不包含 `Debug.Continue()`。
只有明确需要运行且机械安全条件满足时，才使用 `OzoneRun`。

关闭 Ozone 后双击 `Stop-Ozone-OpenOCD.cmd`，释放 DAPLink 和端口。为其他
项目启动时，也可以把对应项目文件夹拖到停止脚本上。CLion 和 Ozone 不能
同时启动各自的 OpenOCD 调试会话。

## 唯一配置源与换工程复用

工具路径、构建preset、探针、端口、Watch统一位于
`tools/Stm32-WorkflowConfig.psd1`。换电脑或工具安装位置改变时只修改此文件，
不需要分别编辑CLion与Ozone脚本。

脚本适用于包含以下内容的 STM32 CMake 工程：

- 一个 `.ioc` 文件；
- 根目录存在 `CMakeLists.txt`；
- 存在名为 `debug` 的 CMake configure/build preset；
- 构建产物位于项目的 `build` 目录下。

将 `tools` 和项目级 `.cmd` 入口复制到新工程，并调整唯一配置文件。随后在
新工程根目录执行：

```powershell
pwsh.exe -NoLogo -NoProfile -File .\tools\Invoke-Stm32Workflow.ps1 `
  -ProjectDir D:\path\to\project -Mode Prepare
```

型号无法从 `.ioc` 自动识别时，显式传入：

```powershell
pwsh.exe -NoLogo -NoProfile -File .\tools\Open-Ozone.ps1 `
  -ProjectDir D:\path\to\project `
  -Device STM32F407IG `
  -Stm32Family stm32f4x
```

如果新工程不存在唯一 `.ioc`，不要猜测型号；显式向底层脚本传入 `-Device`
和 `-Stm32Family`，或先为该工程补齐自己的配置入口。
