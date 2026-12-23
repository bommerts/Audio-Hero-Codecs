# Builds the codec and runs every test.
#   .\test.ps1          release build and tests (ffmpeg on the PATH adds the reference checks)
#   .\test.ps1 -Asan    the same under AddressSanitizer (memory-error checker)
param([switch]$Asan)
$ErrorActionPreference = 'Stop'
$root = $PSScriptRoot
$previousPath = $env:PATH
$previousAsan = $env:ASAN_OPTIONS

function Invoke-Checked([string]$what, [scriptblock]$run) {
    & $run
    if ($LASTEXITCODE -ne 0) { throw "$what failed (exit $LASTEXITCODE)" }
}

Invoke-Checked 'Rust unit tests' { cargo test --manifest-path "$root\Cargo.toml" --lib --bins }

if ($Asan) {
    # Use an MSVC toolset that includes the sanitizer runtime. Rust needs
    # a compiler with -Zsanitizer=address support (normally nightly).
    $vs = & "${env:ProgramFiles(x86)}\Microsoft Visual Studio\Installer\vswhere.exe" -latest -property installationPath
    $toolset = (Get-ChildItem "$vs\VC\Tools\MSVC" -Directory |
        Where-Object { Test-Path "$($_.FullName)\bin\Hostx64\x64\clang_rt.asan_dynamic-x86_64.dll" } |
        Sort-Object Name | Select-Object -Last 1)
    if (-not $toolset) { throw 'No MSVC toolset with AddressSanitizer is installed.' }
    $ver = ($toolset.Name -split '\.')[0..1] -join '.'
    $build = "$root\target\compat-asan"
    Invoke-Checked 'asan build' {
        cmd /c "`"$vs\Common7\Tools\VsDevCmd.bat`" -arch=x64 -host_arch=x64 -vcvars_ver=$ver >nul 2>&1 && cmake -S `"$root`" -B `"$build`" -G `"NMake Makefiles`" -DCMAKE_BUILD_TYPE=RelWithDebInfo -DAHMP3_ASAN=ON >nul && cmake --build `"$build`" --target ahmp3_tests"
    }
    $env:PATH = "$($toolset.FullName)\bin\Hostx64\x64;$env:PATH"
    $bin = $build
    Remove-Item "$build\asan-report*" -ErrorAction SilentlyContinue
    Push-Location $root
    $env:ASAN_OPTIONS = 'log_path=target\compat-asan\asan-report'
} else {
    $build = "$root\target\compat"
    Invoke-Checked 'configure' { cmake -S $root -B $build -A x64 | Out-Null }
    Invoke-Checked 'build' { cmake --build $build --target ahmp3_tests --config Release -- /v:m /nologo }
    $bin = "$build\Release"
    Push-Location $root
}

try {
    $scratch = Join-Path $build "test-data"
    if (Test-Path -LiteralPath $scratch) { Remove-Item -LiteralPath $scratch -Recurse -Force }
    New-Item -ItemType Directory -Force "$build\test-data" | Out-Null
    Invoke-Checked 'tests' { & "$bin\ahmp3_tests.exe" "$build\test-data" }
    if ($Asan) {
        $reports = @(Get-ChildItem "$build\asan-report*" -ErrorAction SilentlyContinue)
        if ($reports) { Get-Content $reports[0].FullName -TotalCount 60; throw 'AddressSanitizer reported a memory error.' }
        'AddressSanitizer: no memory errors.'
    }
    'All tests passed.'
    Remove-Item -LiteralPath $scratch -Recurse -Force
} finally {
    Pop-Location
    $env:PATH = $previousPath
    $env:ASAN_OPTIONS = $previousAsan
}
