param(
    [string]$StackRoot = 'D:\Texas Instruments\ZStack-CC2530-2.5.1a',
    [string]$IarBuild = 'D:\IoT\workbench\common\bin\IarBuild.exe',
    [ValidateSet('CoordinatorEB', 'EndDeviceEB')]
    [string[]]$Configuration = @('CoordinatorEB', 'EndDeviceEB'),
    [string]$Stage = 'D:\IoT\.iot-zstack-build'
)

$ErrorActionPreference = 'Stop'
$projectRoot = (Resolve-Path (Join-Path $PSScriptRoot '..\..')).Path
$sample = 'Projects\zstack\Samples\end_test'
$source = Join-Path $StackRoot $sample
$destination = Join-Path $Stage $sample
$artifacts = Join-Path $projectRoot '.build\cc2530'
$evidence = Join-Path $projectRoot 'docs\evidence'
if (!(Test-Path -LiteralPath $IarBuild) -or !(Test-Path -LiteralPath "$source\CC2530DB\GenericApp.ewp")) {
    throw '未找到 IarBuild 或 ZStack end_test'
}

New-Item -ItemType Directory -Force -Path $destination, $artifacts, $evidence | Out-Null
foreach ($relative in @('Components', 'Projects\zstack\Libraries', 'Projects\zstack\Tools', 'Projects\zstack\ZMain')) {
    $target = Join-Path $Stage $relative
    if (!(Test-Path -LiteralPath $target)) {
        Copy-Item -LiteralPath (Join-Path $StackRoot $relative) -Destination $target -Recurse
    }
}
$linkerRelative = 'Projects\zstack\Tools\CC2530DB\f8w2530.xcl'
$linkerText = Get-Content -LiteralPath (Join-Path $StackRoot $linkerRelative) -Raw
$linkerText = $linkerText -replace '(?m)^//(?=-M\(CODE\)\[|_NR_OF_BANKS\+_FIRST_BANK_ADDR=0x8000)', ''
if ($linkerText -notmatch '(?m)^-M\(CODE\)\[') { throw '未找到 CC2530 代码银行地址转换' }
[IO.File]::WriteAllText((Join-Path $Stage $linkerRelative), $linkerText)

New-Item -ItemType Directory -Force -Path "$destination\CC2530DB", "$destination\Source" | Out-Null
foreach ($file in @('OSAL_GenericApp.c', 'GenericApp.h')) {
    Copy-Item -LiteralPath "$source\Source\$file" -Destination "$destination\Source"
}
foreach ($file in @('GenericApp.c', 'display.c', 'display.h')) {
    $sourceText = Get-Content -LiteralPath "$PSScriptRoot\$file" -Raw
    [IO.File]::WriteAllText("$destination\Source\$file", ($sourceText -replace '(?<!\r)\n', "`r`n"))
}
Copy-Item -LiteralPath (Join-Path $projectRoot 'OLED_Font.h') -Destination "$destination\Source"
foreach ($file in @('Delay.c', 'Delay.h')) {
    Copy-Item -LiteralPath (Join-Path (Split-Path -Parent $projectRoot) "MPU6050\$file") -Destination "$destination\Source"
}

$inputProject = "$source\CC2530DB\GenericApp.ewp"
$project = "$destination\CC2530DB\GenericApp.ewp"
$xml = [xml]::new()
$xml.PreserveWhitespace = $true
$xml.Load($inputProject)
foreach ($config in $xml.project.configuration) {
    $cc = $config.settings | Where-Object { $_.name -eq 'ICC8051' }
    $defines = $cc.data.option | Where-Object { $_.name -eq 'CCDefines' }
    if (!$defines) { throw '未找到 IAR 编译器预处理宏' }
    foreach ($item in @($defines.state | Where-Object { $_ -in @('MT_TASK', 'ZTOOL_P1') })) {
        $null = $defines.RemoveChild(($defines.SelectSingleNode("state[.='$item']")))
    }
    $coordinator = [int]($config.name -eq 'CoordinatorEB')
    foreach ($macro in @('HAL_LCD=0','HAL_KEY=0','HAL_UART=0',"IOT_COORDINATOR=$coordinator")) {
        $element = $xml.CreateElement('state')
        $element.InnerText = $macro
        $null = $defines.AppendChild($element)
    }

    $linker = $config.settings | Where-Object { $_.name -eq 'XLINK' }
    foreach ($setting in @{
        AllowExtraOutput = '1'
        GenerateExtraOutput = '1'
        ExtraOutputFormat = '23'
    }.GetEnumerator()) {
        $item = $linker.data.option | Where-Object { $_.name -eq $setting.Key }
        $item.state = $setting.Value
    }
}
foreach ($name in @('display.c')) {
    $file = $xml.CreateElement('file')
    $node = $xml.CreateElement('name')
    $node.InnerText = '$PROJ_DIR$\..\Source\' + $name
    $null = $file.AppendChild($node)
    $null = $xml.project.AppendChild($file)
}
$xml.Save($project)

foreach ($target in $Configuration) {
    $buildLog = & $IarBuild $project -build $target -log warnings 2>&1
    $buildExit = $LASTEXITCODE
    $buildLog | Tee-Object -FilePath "$evidence\cc2530-$target.log"
    if ($buildExit -ne 0) { throw "IAR $target 编译失败，退出码 $buildExit" }
    $output = "$destination\CC2530DB\$target\Exe"
    # XLINK uses .a51 for Intel-extended output unless the filename is overridden.
    Copy-Item -LiteralPath "$output\GenericApp.a51" -Destination "$artifacts\$target.hex"
    Copy-Item -LiteralPath "$output\GenericApp.d51" -Destination "$artifacts\$target.d51"
}
