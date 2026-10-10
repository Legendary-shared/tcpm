$ErrorActionPreference = 'Stop'

$gccPath = 'C:\Users\caijiaqi\AppData\Local\Programs\WinLibs-UCRT\mingw64\bin\gcc.exe'
if (-not (Test-Path -LiteralPath $gccPath)) {
    $gccCommand = Get-Command gcc -ErrorAction Stop
    $gccPath = $gccCommand.Source
}

$gccDirectory = Split-Path -Parent $gccPath
$env:Path = $gccDirectory + [System.IO.Path]::PathSeparator + $env:Path

$projectRoot = (Resolve-Path (Join-Path $PSScriptRoot '..\..')).Path
$testSource = Join-Path $PSScriptRoot 'tcpm_logic_test.c'
$systickTestSource = Join-Path $PSScriptRoot 'tcpm_systick_test.c'
$tcpcSource = Join-Path $projectRoot 'User\tcpm\tcpm_tcpc.c'
$appSource = Join-Path $projectRoot 'User\tcpm\tcpm_app.c'
$timeSource = Join-Path $projectRoot 'User\tcpm\tcpm_time.c'
$stateSource = Join-Path $projectRoot 'User\tcpm\tcpm_state.c'
$ccSource = Join-Path $projectRoot 'User\tcpm\tcpm_cc.c'
$pdSource = Join-Path $projectRoot 'User\tcpm\tcpm_pd.c'
$i2cSource = Join-Path $projectRoot 'User\tcpm\tcpm_i2c.c'
$altSource = Join-Path $projectRoot 'User\tcpm\tcpm_altmode.c'
$testBinary = Join-Path ([System.IO.Path]::GetTempPath()) 'tcpm_logic_test.exe'
$systickTestBinary = Join-Path ([System.IO.Path]::GetTempPath()) 'tcpm_systick_test.exe'

# Hardware configuration regression check: TCPM I2C must use standard-mode 100 kHz.
if ((Get-Content -LiteralPath $i2cSource -Raw) -notmatch 'Init\.ClockSpeed\s*=\s*100000u') {
    throw 'TCPM I2C clock must be configured to 100 kHz.'
}

# TCPCI 的 COMMAND、TRANSMIT 和 W1C 写入可能已被 TCPC 接收，即使 MCU 得到超时。
# 因此底层通用写接口必须是单次提交，不能在该层循环重试并重复产生副作用。
$i2cText = Get-Content -LiteralPath $i2cSource -Raw
$writeFunctionWithRetry = '(?s)tcpm_status_t\s+tcpm_i2c_write\s*\([^)]*\)\s*\{.*?for\s*\(\s*attempt'
if ($i2cText -match $writeFunctionWithRetry) {
    throw 'TCPM I2C write must be a single submission without a retry loop.'
}

# 保留启用配置的完整回归，防止暂时屏蔽后原功能失去测试覆盖。
& $gccPath -std=c99 -Wall -Wextra -Werror -DTCPM_HOST_TEST -DC_TCPM_ALT_MODE_ENABLE=1 -DC_TCPM_VCONN_SWAP_FORCE_REJECT=0 -I (Join-Path $projectRoot 'User\tcpm') $testSource $tcpcSource $appSource $timeSource $stateSource $ccSource $pdSource $altSource -o $testBinary
if ($LASTEXITCODE -ne 0) {
    exit $LASTEXITCODE
}

& $testBinary
if ($LASTEXITCODE -ne 0) {
    exit $LASTEXITCODE
}

# 显式覆盖总开关为0，验证关闭时基本供电/交换/USB仍工作。
$altDisabledBinary = Join-Path ([System.IO.Path]::GetTempPath()) 'tcpm_alt_disabled_test.exe'
& $gccPath -std=c99 -Wall -Wextra -Werror -DTCPM_HOST_TEST -DC_TCPM_ALT_MODE_ENABLE=0 -I (Join-Path $projectRoot 'User\tcpm') $testSource $tcpcSource $appSource $timeSource $stateSource $ccSource $pdSource $altSource -o $altDisabledBinary
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
& $altDisabledBinary --alt-disabled
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

& $gccPath -std=c99 -Wall -Wextra -Werror -DTCPM_HOST_TEST -I (Join-Path $projectRoot 'User\tcpm') $systickTestSource -o $systickTestBinary
if ($LASTEXITCODE -ne 0) {
    exit $LASTEXITCODE
}

& $systickTestBinary
if ($LASTEXITCODE -ne 0) {
    exit $LASTEXITCODE
}

# Exercise the MCU board branch with hardware mocked only at the HAL GPIO boundary.
$gpioTestBinary = Join-Path ([System.IO.Path]::GetTempPath()) 'tcpm_ps8802_test.exe'
& $gccPath -std=c99 -Wall -Wextra -Werror -I (Join-Path $projectRoot 'MDK-Project\Platform\PY32F003\Inc') -I (Join-Path $projectRoot 'User') (Join-Path $PSScriptRoot 'tcpm_ps8802_test.c') -o $gpioTestBinary
if ($LASTEXITCODE -ne 0) {
    exit $LASTEXITCODE
}
& $gpioTestBinary
if ($LASTEXITCODE -ne 0) {
    exit $LASTEXITCODE
}

# Run actual I2C receive code with register flags and SysTick simulated.
$i2cIrqTestBinary = Join-Path ([System.IO.Path]::GetTempPath()) 'tcpm_i2c_irq_test.exe'
& $gccPath -std=c99 -Wall -Wextra -Werror -I (Join-Path $projectRoot 'MDK-Project\Platform\PY32F003\Inc') -I (Join-Path $projectRoot 'User') (Join-Path $PSScriptRoot 'tcpm_i2c_irq_test.c') -o $i2cIrqTestBinary
if ($LASTEXITCODE -ne 0) {
    exit $LASTEXITCODE
}
& $i2cIrqTestBinary
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

# 默认已允许D；额外关闭两路许可，保留C/E-only配置的独立回归。
$fourLaneBinary = Join-Path ([System.IO.Path]::GetTempPath()) 'tcpm_dp_four_lane_test.exe'
& $gccPath -std=c99 -Wall -Wextra -Werror -DTCPM_HOST_TEST -DC_TCPM_ALT_MODE_ENABLE=1 -DC_TCPM_DP_2LANE_ALLOWED=0 -I (Join-Path $projectRoot 'User\tcpm') $testSource $tcpcSource $appSource $timeSource $stateSource $ccSource $pdSource $altSource -o $fourLaneBinary
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
& $fourLaneBinary
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
$hpdBinary = Join-Path ([System.IO.Path]::GetTempPath()) 'tcpm_hpd_timer_test.exe'
& $gccPath -std=c99 -Wall -Wextra -Werror -I (Join-Path $projectRoot 'MDK-Project\Platform\PY32F003\Inc') -I (Join-Path $projectRoot 'User') (Join-Path $projectRoot 'MDK-Project\Platform\PY32F003\Tests\tcpm_hpd_test.c') -o $hpdBinary
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
& $hpdBinary
exit $LASTEXITCODE
