# @File build_exe.ps1
# @Desc 一键构建 fanuc-ls2tp 单文件 exe 与 Python wheel
# @Note 在项目根目录执行，产物输出到 dist\fanuc-ls2tp.exe 与 dist\fanuc_ls2tp-*.whl

# ------- 环境准备 -------
$ErrorActionPreference = "Stop"
[Console]::OutputEncoding = [System.Text.Encoding]::UTF8
$OutputEncoding = [System.Text.Encoding]::UTF8

$projectRoot = Split-Path -Parent $PSScriptRoot
Set-Location $projectRoot

$env:PYINSTALLER_CONFIG_DIR = Join-Path $projectRoot "build\pyi_cache"

# ------- 构建单文件 exe -------
uv run pyinstaller --noconfirm --clean --onefile --console "--runtime-tmpdir=." --name fanuc-ls2tp --paths src --collect-submodules fanuc_ls2tp scripts/run_cli.py
if ($LASTEXITCODE -ne 0) {
    throw "pyinstaller 构建失败, 退出码 $LASTEXITCODE"
}
Remove-Item -Path (Join-Path $projectRoot "fanuc-ls2tp.spec") -Force -ErrorAction SilentlyContinue

# ------- 构建 wheel -------
uv build --wheel --out-dir dist
if ($LASTEXITCODE -ne 0) {
    throw "uv build 构建 wheel 失败, 退出码 $LASTEXITCODE"
}

# ------- 校验产物 -------
$exePath = Join-Path $projectRoot "dist\fanuc-ls2tp.exe"
if (-not (Test-Path $exePath)) {
    throw "未找到 exe 产物: $exePath"
}
$wheelFile = Get-ChildItem -Path (Join-Path $projectRoot "dist") -Filter "fanuc_ls2tp-*.whl" -File | Select-Object -First 1
if (-not $wheelFile) {
    throw "未找到 wheel 产物: dist\fanuc_ls2tp-*.whl"
}

$exeSizeMB = [math]::Round((Get-Item $exePath).Length / 1MB, 2)
$wheelSizeKB = [math]::Round($wheelFile.Length / 1KB, 2)
Write-Host "exe: $exePath ($exeSizeMB MB)"
Write-Host "wheel: $($wheelFile.FullName) ($wheelSizeKB KB)"
