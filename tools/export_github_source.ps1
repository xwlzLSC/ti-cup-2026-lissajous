param(
    [string]$SourceRoot = (Split-Path -Parent $PSScriptRoot),
    [string]$DestinationRoot = (Join-Path (Split-Path -Parent $PSScriptRoot) 'output\github\ti-cup-2026-lissajous')
)

$ErrorActionPreference = 'Stop'
$source = (Resolve-Path -LiteralPath $SourceRoot).Path
$destination = [IO.Path]::GetFullPath($DestinationRoot)
if ($destination.TrimEnd('\') -eq $source.TrimEnd('\')) {
    throw 'The export must use a separate directory.'
}
New-Item -ItemType Directory -Force -Path $destination | Out-Null
$manifest = [Collections.Generic.List[object]]::new()

function Copy-SourceFile([string]$RelativeSource, [string]$RelativeTarget) {
    $from = Join-Path $source $RelativeSource
    $to = Join-Path $destination $RelativeTarget
    $hash = (Get-FileHash -LiteralPath $from -Algorithm SHA256).Hash
    if (Test-Path -LiteralPath $to) {
        if ((Get-FileHash -LiteralPath $to -Algorithm SHA256).Hash -ne $hash) {
            throw "Export conflict, refusing to overwrite: $RelativeTarget"
        }
    } else {
        New-Item -ItemType Directory -Force -Path (Split-Path -Parent $to) | Out-Null
        Copy-Item -LiteralPath $from -Destination $to
    }
    if ((Get-FileHash -LiteralPath $to -Algorithm SHA256).Hash -ne $hash) {
        throw "Copy hash mismatch: $RelativeTarget"
    }
    $manifest.Add([PSCustomObject]@{
        source = $RelativeSource.Replace('\', '/')
        exported = $RelativeTarget.Replace('\', '/')
        sha256 = $hash.ToLowerInvariant()
        bytes = (Get-Item -LiteralPath $to).Length
    })
}

function Copy-SourceTree([string]$RelativeSource, [string]$RelativeTarget) {
    $base = Join-Path $source $RelativeSource
    foreach ($file in (Get-ChildItem -LiteralPath $base -Recurse -File | Sort-Object FullName)) {
        $relative = $file.FullName.Substring($base.Length + 1)
        if ($relative -match '(^|\\)(__pycache__|\.pytest_cache|\.git)(\\|$)' -or
            $file.Extension -in '.pyc', '.pyo') { continue }
        Copy-SourceFile (Join-Path $RelativeSource $relative) (Join-Path $RelativeTarget $relative)
    }
}

$stm32 = 'Apollo_LCD\Apollo_LCD'
foreach ($tree in @('Core', 'Drivers', 'tests')) {
    Copy-SourceTree "$stm32\$tree" "stm32\$tree"
}
foreach ($file in @('Apollo_LCD.ioc', 'STM32F429IGTX_FLASH.ld', 'STM32F429IGTX_RAM.ld',
                    '.project', '.cproject', '.mxproject', '.clang-format', '.eide\eide.yml')) {
    Copy-SourceFile "$stm32\$file" "stm32\$file"
}

$fpga = 'Apollo_LCD\second\second\PhasedArrayUltrasonic\PhasedArrayUltrasonic'
Copy-SourceTree "$fpga\PhasedArrayUltrasonic.srcs" 'fpga\PhasedArrayUltrasonic.srcs'
Copy-SourceFile "$fpga\PhasedArrayUltrasonic.xpr" 'fpga\PhasedArrayUltrasonic.xpr'

foreach ($file in @('task5_cv_single.py', 'config.yaml', 'protocol.py', 'camera.py',
                    'vision.py', 'opencv_main.py', 'controller.py', 'main.py',
                    'circle_detector.py', 'frequency_scanner.py', 'extract_points.py',
                    'replay_captured_events.py', 'test_auto_lock_circle.py')) {
    Copy-SourceFile "raspberry_pi_vision\$file" "raspberry_pi_vision\$file"
}
Copy-SourceTree 'raspberry_pi_vision\tests' 'raspberry_pi_vision\tests'
foreach ($baseline in @('20260802_cv_r12_before_circle_closed_loop_fix',
                        '20260802_cv_r13_before_non_circle_phase_fix',
                        '20260802_cv_r14_before_circle_drift_fix',
                        '20260802_cv_r15_before_target_artifact_fix',
                        '20260802_cv_r16_before_high_frequency_recovery')) {
    $file = "raspberry_pi_vision\versions\$baseline\task5_cv_single.py"
    Copy-SourceFile $file $file
}
Copy-SourceFile 'diagnostics\20260802_user_no_circle\02_target_mask.png' `
                'diagnostics\20260802_user_no_circle\02_target_mask.png'
Copy-SourceFile 'tmp\video_10khz_circle\frame_012.00s.jpg' 'docs\images\hardware-circle.jpg'
Copy-SourceTree 'lissajous_virtual_scope' 'extras\virtual_scope'
Copy-SourceFile '李萨如图形显示控制装置（F题）.pdf' 'docs\problem-statement.pdf'
Copy-SourceFile 'tools\export_github_source.ps1' 'tools\export_github_source.ps1'

$manifestPath = Join-Path $destination 'docs\SOURCE_MANIFEST.csv'
$manifest | Sort-Object exported | Export-Csv -LiteralPath $manifestPath -NoTypeInformation -Encoding utf8
Write-Output ("Exported {0} unchanged files ({1:N2} MiB) to {2}" -f
    $manifest.Count, (($manifest | Measure-Object bytes -Sum).Sum / 1MB), $destination)
