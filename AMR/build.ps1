param([string]$Toolchain)
$ErrorActionPreference = 'Stop'
if (!$Toolchain) {
    $cc = Get-Command arm-none-eabi-gcc.exe -ErrorAction SilentlyContinue
    if ($cc) { $Toolchain = Split-Path $cc.Source }
    else {
        $local = Get-Item 'D:/STM32CubeIDE_1.17.0/STM32CubeIDE/plugins/com.st.stm32cube.ide.mcu.externaltools.gnu-tools-for-stm32.*/tools/bin/arm-none-eabi-gcc.exe' -ErrorAction SilentlyContinue | Select-Object -First 1
        if (!$local) { throw '请通过 -Toolchain 指定含 arm-none-eabi-gcc.exe 的 bin 目录。' }
        $Toolchain = $local.DirectoryName
    }
}
& python -X utf8 (Join-Path $PSScriptRoot 'Firmware/Tools/build_gcc.py') --toolchain $Toolchain
exit $LASTEXITCODE
