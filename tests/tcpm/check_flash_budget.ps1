param(
    [string]$MapPath = (Join-Path $PSScriptRoot '..\..\MDK-Project\Output_PY32F003\PY32F003_TCPM_LDR6021.map'),
    [int]$MaxFlashBytes = 28656
)

$ErrorActionPreference = 'Stop'

# 使用链接器实际装载区大小：包括代码、只读数据、RW初值及对齐填充。
# 不使用源码行数或仅Code列，避免把“看起来变短”误判为Flash减少。
# 2026-09-17: 在原SVDM基线上增加被抢占发现恢复、Soft Reset重启和HPD IRQ
# 有界队列后的基线为28656字节；仍只占PY32F003 64KB Flash的约44%。
# 芯片上限由新map读取为65536字节；不能再读取002B旧产物计算剩余空间。
$mapText = Get-Content -LiteralPath $MapPath -Raw
if ($mapText -notmatch 'Load Region LR_IROM1 \(Base: 0x[0-9a-fA-F]+, Size: 0x([0-9a-fA-F]+), Max: 0x([0-9a-fA-F]+)') {
    throw 'Cannot find LR_IROM1 in the linker map.'
}
$flashBytes = [Convert]::ToInt32($matches[1], 16)
$deviceBytes = [Convert]::ToInt32($matches[2], 16)
Write-Output "Flash: $flashBytes bytes; budget: $MaxFlashBytes; device: $deviceBytes"
if (($flashBytes -gt $MaxFlashBytes) -or ($flashBytes -gt $deviceBytes)) {
    throw 'Flash budget exceeded.'
}
Write-Output 'TCPM flash budget: PASS'
