$ErrorActionPreference = 'Stop'
# Read-only check: configuration correctness is NOT board/firmware validation.
[xml]$project = Get-Content (Join-Path $PSScriptRoot 'Project.uvprojx') -Raw
$optionsPath = Join-Path $PSScriptRoot 'Project.uvoptx'
$options = $null
if (Test-Path -LiteralPath $optionsPath) {
    [xml]$options = Get-Content -LiteralPath $optionsPath -Raw
}
$target = $project.Project.Targets.Target
$common = $target.TargetOption.TargetCommonOption
$arm = $target.TargetOption.TargetArmAds
if ($common.Device -ne 'PY32F003x8' -or
    $target.TargetName -ne 'PY32F003_TCPM_LDR6021') {
    throw 'Device/target mismatch.'
}
if ($options -and $options.ProjectOpt.Target.TargetName -ne $target.TargetName) {
    throw 'Local debug target mismatch.'
}
if ($arm.Cads.VariousControls.Define -ne 'USE_HAL_DRIVER,PY32F003x8') {
    throw 'Incorrect device preprocessor definition.'
}
foreach ($name in @('IROM', 'OCR_RVCT4')) {
    $memory = $arm.ArmAdsMisc.OnChipMemories.$name
    if ($memory.StartAddress -ne '0x8000000' -or $memory.Size -ne '0x10000') {
        throw 'Flash must be 64KB at 0x08000000.'
    }
}
foreach ($name in @('IRAM', 'OCR_RVCT9')) {
    $memory = $arm.ArmAdsMisc.OnChipMemories.$name
    if ($memory.StartAddress -ne '0x20000000' -or $memory.Size -ne '0x2000') {
        throw 'RAM must be 8KB at 0x20000000.'
    }
}
$files = @($target.Groups.Group.Files.File | Where-Object { $_ })
foreach ($file in $files) {
    if (!(Test-Path -LiteralPath (Join-Path $PSScriptRoot $file.FilePath))) {
        throw "Missing source: $($file.FilePath)"
    }
    if ($file.FilePath -match 'startup_py32f002|PY32F002B_HAL_Driver|system_py32f002b') {
        throw "Old device source still selected: $($file.FilePath)"
    }
}
if (!($files.FileName -contains 'startup_py32f003x8.s')) { throw 'Missing 003 startup.' }
if ($arm.Cads.VariousControls.IncludePath -match 'PY32F002B_HAL_Driver') {
    throw 'Old HAL include path still selected.'
}
if ($common.OutputDirectory -ne '.\Output_PY32F003\') { throw 'Output must be isolated.' }
$packRoot = Join-Path $env:LOCALAPPDATA 'Arm\Packs\Puya\PY32F0xx_DFP\1.2.0'
$resources = @($common.RegisterFile, $common.SFDFile, $common.FlashDriverDll)
if ($options) {
    $resources += @($options.ProjectOpt.Target.TargetOption.TargetDriverDllRegistry.SetRegEntry |
        Where-Object { $_.Key -in @('JL2CM3','UL2CM3') } | ForEach-Object { $_.Name })
}
foreach ($item in $resources) {
    if ($item -notmatch '\$\$Device:PY32F003x8\$([^\)]+)') {
        throw "Invalid device resource: $item"
    }
    if (!(Test-Path -LiteralPath (Join-Path $packRoot $matches[1]))) {
        throw "Missing pack resource: $($matches[1])"
    }
}
Write-Output 'PY32F003 Keil configuration: PASS (64KB Flash / 8KB RAM).'
Write-Output 'Configuration-only check; run GPIO/logic tests and Keil build separately.'
