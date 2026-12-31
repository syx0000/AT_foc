$ErrorActionPreference = 'Stop'
Push-Location (Join-Path $PSScriptRoot '..')
try {
    New-Item -ItemType Directory -Force tmp | Out-Null
    $compiler = if (Test-Path 'C:/Program Files/LLVM/bin/clang.exe') { 'C:/Program Files/LLVM/bin/clang.exe' } else { 'clang' }
    $flags = if ($compiler -ne 'clang') {
        '-ffreestanding', '-fno-builtin', '-fuse-ld=lld', '-nostdlib', '-Wl,/entry:main,/subsystem:console'
    } else { @() }
    & $compiler @flags -O2 -I tests/host -I project/config -I project/inc -I project/bsp -I project/foc/foc_app -I project/foc/foc_kernel tests/motor_speed_dob_test.c project/foc/foc_kernel/motor_speed_pi.c project/foc/foc_kernel/motor_speed_dob.c project/foc/foc_kernel/motor_ramp.c project/foc/foc_kernel/motor_direction.c -o tmp/motor_speed_dob_test.exe
    if ($LASTEXITCODE -ne 0) { throw 'DOB test compilation failed' }
    & ./tmp/motor_speed_dob_test.exe
    if ($LASTEXITCODE -ne 0) { throw "Speed DOB regression failed at line $LASTEXITCODE" }
    Write-Output 'RS485 speed PI, DOB and CAN ceiling tests passed'
} finally { Pop-Location }
