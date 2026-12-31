$ErrorActionPreference = 'Stop'
Push-Location (Join-Path $PSScriptRoot '..')
try {
    New-Item -ItemType Directory -Force tmp | Out-Null
    & 'C:/Program Files/LLVM/bin/clang.exe' -O2 -ffreestanding -fno-builtin -ffunction-sections `
        -DAT32F456CEU7 -DUSE_STDPERIPH_DRIVER -I libraries/cmsis/cm4/device_support `
        -I libraries/cmsis/cm4/core_support -I libraries/drivers/inc -I project/config `
        -I project/inc -I project/bsp -I project/foc/foc_app -I project/foc/foc_kernel `
        tests/motor_can_current_limit_test.c `
        -fuse-ld=lld -nostdlib '-Wl,/entry:main,/subsystem:console,/opt:ref' `
        -o tmp/motor_can_current_limit_test.exe
    if ($LASTEXITCODE -ne 0) { throw 'CAN current limit test compilation failed' }
    & ./tmp/motor_can_current_limit_test.exe
    if ($LASTEXITCODE -ne 0) { throw "CAN current limit regression failed at line $LASTEXITCODE" }
    Write-Output 'CAN RMS limit tests passed for all 65536 payload values'
} finally { Pop-Location }
