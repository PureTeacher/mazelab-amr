param([string]$Programmer='STM32_Programmer_CLI.exe',[string]$ProbeSerial)
$ErrorActionPreference='Stop'
$bin=Join-Path $PSScriptRoot 'Firmware/BuildGCC/Week4_Part2.hex'
$report=Get-Content (Join-Path $PSScriptRoot 'Firmware/BuildGCC/build_result.json') -Raw | ConvertFrom-Json
if (!$report.success -or (Get-FileHash $bin).Hash -ne $report.artifacts_sha256.'Week4_Part2.hex') { throw 'HEX 未通过构建记录校验。' }
$connect=@('port=SWD')
if ($ProbeSerial) { $connect+="sn=$ProbeSerial" }
& $Programmer -c @connect -w $bin -v -rst
exit $LASTEXITCODE
