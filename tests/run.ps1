param(
    [string]$Compiler = 'D:\RT-ThreadStudio\repo\Extract\ToolChain_Support_Packages\ARM\GNU_Tools_for_ARM_Embedded_Processors\5.4.1\bin\arm-none-eabi-gcc.exe',
    [string]$Qemu = 'D:\RT-ThreadStudio\platform\env_released\env\tools\qemu\qemu32\qemu-system-arm.exe'
)
$ErrorActionPreference = 'Stop'
$balanceRoot = Split-Path -Parent $PSScriptRoot
Push-Location $balanceRoot
try {
    New-Item -ItemType Directory -Path Debug/tests -Force | Out-Null
    & $Compiler '-mcpu=cortex-m3' '-mthumb' '-O2' '-Wall' '-Wextra' '-Werror' '-nostartfiles' '--specs=nosys.specs' '-Itests/stubs' 'tests/test_balance.c' 'tests/test_control_flow.c' 'tests/test_remote.c' 'tests/test_oled.c' 'applications/app/oled_view.c' 'applications/control/balance_algorithm.c' 'applications/control/control_snapshot.c' 'applications/comm/bluetooth_protocol.c' '-T' 'tests/test.ld' '-o' 'Debug/tests/test_balance.elf' '-lm' '-lc' '-lgcc'
    if ($LASTEXITCODE -ne 0) { throw 'Test compilation failed' }
    & $Qemu -M lm3s6965evb -nographic -monitor none -serial none -semihosting-config enable=on,target=native -kernel Debug/tests/test_balance.elf
    if ($LASTEXITCODE -ne 0) { throw 'Tests failed' }
    & $Compiler '-mcpu=cortex-m3' '-mthumb' '-O2' '-Wall' '-Wextra' '-Werror' '-DTEST_UART3_RUNTIME' '-nostartfiles' '--specs=nosys.specs' '-Itests/stubs' 'tests/test_uart3.c' 'applications/control/control_snapshot.c' 'applications/comm/bluetooth_protocol.c' '-T' 'tests/test.ld' '-o' 'Debug/tests/test_uart3.elf' '-lc' '-lgcc'
    if ($LASTEXITCODE -ne 0) { throw 'UART3 test compilation failed' }
    & $Qemu -M lm3s6965evb -nographic -monitor none -serial none -semihosting-config enable=on,target=native -kernel Debug/tests/test_uart3.elf
    if ($LASTEXITCODE -ne 0) { throw 'UART3 tests failed' }
} finally { Pop-Location }
