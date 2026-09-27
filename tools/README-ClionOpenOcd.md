# CLion OpenOCD configuration

The normal entry is `STM32-Workflow.cmd` in the project root. Its default
`Prepare` mode configures and builds the firmware, then generates both CLion and
Ozone configurations and verifies all output without connecting hardware.

Close Ozone or any other debugger first because one probe can only be owned by
one OpenOCD/Ozone session at a time.

Close CLion before running the setup. The script refuses to modify CLion's
global OpenOCD path while CLion is running, because the IDE may overwrite that
setting when it exits.

`Setup-ClionOpenOcd.cmd` remains available when only the CLion configuration is
needed. Current RoboMaster C board (STM32F407 + armor-board DAPLink):

```powershell
pwsh.exe -NoLogo -NoProfile -ExecutionPolicy Bypass -File .\tools\Setup-ClionOpenOcd.ps1 `
  -ProjectDir . `
  -Probe cmsis-dap `
  -ConfigurationName "M3508 CAN1 OpenOCD" `
  -OpenClion
```

Tool paths, ports, probe type, build preset, and Watch expressions have one
owner: `tools/Stm32-WorkflowConfig.psd1`. Change that file when moving the
project to another workstation. For another board, copy the `tools` directory
and the `.cmd` files into its CMake project. Usually no parameter change is
needed for another STM32 family. Change `Probe` in the shared configuration when
using `stlink` or `jlink`. For projects with no `.ioc`, a custom
target name, or more than one firmware target, pass `-Stm32Family` and
`-CMakeTarget` explicitly. The script validates all selected OpenOCD files before
writing the CLion run configuration. When using a different OpenOCD package,
pass `-OpenOcdExe` and, if its layout is nonstandard, `-OpenOcdScriptsDir`.
The generated configuration uses CLion's bundled GDB, matching CLion's own
embedded run-configuration format.
When the project already has `.idea/workspace.xml`, the generated OpenOCD
configuration is also selected as the default toolbar run target.
