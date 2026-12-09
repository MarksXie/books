<#
.SYNOPSIS
    《从零构建具身智能》Windows 11 算力主机 100% 零污染单目录 GPU 训练沙盒构建脚本。

.DESCRIPTION
    严格遵循 CONVENTIONS.md「Windows 11 主力机零污染隔离红线」：
      1. 绝不开启 WSL2 / Hyper-V 虚拟化底座（100% 保护原生游戏帧率与反作弊内核兼容性）；
      2. 绝不安装系统级 NVIDIA CUDA Toolkit MSI 安装包，仅复用现有的 NVIDIA GeForce 显卡驱动；
      3. 绝不修改系统或用户全局环境变量注册表（HKLM / HKCU Environment）；
      4. 绝不向 C:\Users\<用户名>\AppData 写入 uv、Python、pip、PyTorch 或 HuggingFace 缓存；
      5. 所有二进制程序、Python 3.12 解释器、虚拟环境与缓存 100% 封闭在单一沙盒文件夹内。
    卸载方式：未来任何时候直接将沙盒文件夹彻底删除，即实现 100% 无痕卸载！

.PARAMETER SandboxDir
    沙盒根目录路径，默认为 D:\embodied_gpu_sandbox

.PARAMETER PythonVersion
    沙盒内部托管安装的独立 Python 版本，默认为 3.12

.EXAMPLE
    powershell -ExecutionPolicy Bypass -File ch01_setup\win11_sandbox_setup.ps1
    powershell -ExecutionPolicy Bypass -File ch01_setup\win11_sandbox_setup.ps1 -SandboxDir "E:\gpu_sandbox"
#>

[CmdletBinding()]
param(
    [Parameter(Mandatory = $false)]
    [string]$SandboxDir = "D:\embodied_gpu_sandbox",

    [Parameter(Mandatory = $false)]
    [string]$PythonVersion = "3.12"
)

Set-StrictMode -Version Latest
$ErrorActionPreference = "Stop"

# 1. 解析沙盒绝对路径与当前配套源码仓库位置
$SandboxRoot = [System.IO.Path]::GetFullPath($SandboxDir)
$CompanionSrcDir = [System.IO.Path]::GetFullPath((Join-Path $PSScriptRoot ".."))

Write-Host "========================================================================" -ForegroundColor Cyan
Write-Host "  具身智能 Windows 11 零污染 GPU 算力沙盒初始化程序" -ForegroundColor Cyan
Write-Host "  目标封闭目录 : $SandboxRoot" -ForegroundColor Cyan
Write-Host "========================================================================" -ForegroundColor Cyan

# 2. 创建沙盒内部全部隔离目录（严禁写 C 盘 AppData 或系统临时目录）
$SubDirs = @(
    "bin",
    ".uv_cache",
    ".python_install",
    ".pip_cache",
    ".torch_cache",
    ".hf_cache",
    ".tmp",
    "workspace"
)

New-Item -ItemType Directory -Force -Path $SandboxRoot | Out-Null
foreach ($sub in $SubDirs) {
    New-Item -ItemType Directory -Force -Path (Join-Path $SandboxRoot $sub) | Out-Null
}

# 3. 锁定当前 PowerShell 进程局部环境变量（进程退出即自动失效，不写注册表！）
$env:UV_CACHE_DIR          = Join-Path $SandboxRoot ".uv_cache"
$env:UV_PYTHON_INSTALL_DIR = Join-Path $SandboxRoot ".python_install"
$env:UV_NO_MODIFY_PATH     = "1"
$env:PIP_CACHE_DIR         = Join-Path $SandboxRoot ".pip_cache"
$env:TORCH_HOME            = Join-Path $SandboxRoot ".torch_cache"
$env:HF_HOME               = Join-Path $SandboxRoot ".hf_cache"
$env:MPLCONFIGDIR          = Join-Path $SandboxRoot ".tmp\matplotlib"
$env:TEMP                  = Join-Path $SandboxRoot ".tmp"
$env:TMP                   = Join-Path $SandboxRoot ".tmp"
$env:PYTHONUTF8            = "1"

New-Item -ItemType Directory -Force -Path $env:MPLCONFIGDIR | Out-Null

# 4. 检测宿主 NVIDIA 显卡驱动状态（只读查询 nvidia-smi，绝不安装全局 CUDA）
Write-Host "`n[1/5] 检测宿主机 NVIDIA 显卡驱动..." -ForegroundColor Yellow
$NvidiaSmi = Get-Command "nvidia-smi.exe" -ErrorAction SilentlyContinue
if ($null -ne $NvidiaSmi) {
    & $NvidiaSmi.Source --query-gpu=name,driver_version,memory.total --format=csv,noheader
} else {
    Write-Warning "未在系统 PATH 中找到 nvidia-smi.exe，请确认已安装常规 NVIDIA GeForce 显卡驱动 (>= 560.xx)。"
}

# 5. 获取免安装单文件版 uv.exe 至沙盒 bin/ 目录
Write-Host "`n[2/5] 准备沙盒内免安装版 uv 包管理器..." -ForegroundColor Yellow
$UvExe = Join-Path $SandboxRoot "bin\uv.exe"
if (-not (Test-Path $UvExe)) {
    $UvZipUrl = "https://github.com/astral-sh/uv/releases/latest/download/uv-x86_64-pc-windows-msvc.zip"
    $UvZipPath = Join-Path $SandboxRoot ".tmp\uv-win64.zip"
    $UvExtractDir = Join-Path $SandboxRoot ".tmp\uv_extract"

    Write-Host "  正在下载免安装单文件版 uv: $UvZipUrl"
    Invoke-WebRequest -Uri $UvZipUrl -OutFile $UvZipPath -UseBasicParsing
    if (Test-Path $UvExtractDir) {
        Remove-Item -Recurse -Force $UvExtractDir
    }
    Expand-Archive -Path $UvZipPath -DestinationPath $UvExtractDir -Force

    $FoundUv = Get-ChildItem -Path $UvExtractDir -Filter "uv.exe" -Recurse | Select-Object -First 1
    if ($null -eq $FoundUv) {
        throw "解压 uv 压缩包后未找到 uv.exe！"
    }
    Copy-Item -Path $FoundUv.FullName -Destination $UvExe -Force
    Remove-Item -Force $UvZipPath
    Remove-Item -Recurse -Force $UvExtractDir
}
Write-Host "  沙盒局部 uv 版本: $(& $UvExe --version)" -ForegroundColor Green

# 6. 在沙盒内部下载独立 Python 3.12 并创建 .venv 虚拟环境
$VenvDir = Join-Path $SandboxRoot ".venv"
$VenvPython = Join-Path $VenvDir "Scripts\python.exe"

Write-Host "`n[3/5] 在沙盒内创建独立 Python $PythonVersion 虚拟环境 ($VenvDir)..." -ForegroundColor Yellow
& $UvExe venv --python $PythonVersion $VenvDir
if ($LASTEXITCODE -ne 0) {
    throw "创建 Python $PythonVersion 虚拟环境失败（ExitCode=$LASTEXITCODE）。"
}

# 7. 安装本书基础科学计算栈与 cu126 版 PyTorch GPU 计算栈
Write-Host "`n[4/5] 安装科学计算、MuJoCo 仿真与 PyTorch (+cu126) GPU 依赖..." -ForegroundColor Yellow
$BasePackages = @(
    "numpy>=1.26.0",
    "scipy>=1.13.0",
    "mujoco>=3.2.0",
    "gymnasium>=1.0.0",
    "h5py>=3.11.0",
    "pillow>=10.3.0",
    "matplotlib>=3.9.0",
    "onnx>=1.16.0",
    "onnxruntime-gpu>=1.19.0",
    "pyserial>=3.5"
)
& $UvExe pip install --python $VenvPython @BasePackages
if ($LASTEXITCODE -ne 0) {
    throw "安装基础科学计算与仿真依赖失败（ExitCode=$LASTEXITCODE）。"
}

Write-Host "  正在安装自带局部 CUDA Runtime DLL 的 PyTorch (+cu126)..."
& $UvExe pip install --python $VenvPython torch torchvision --index-url "https://download.pytorch.org/whl/cu126"
if ($LASTEXITCODE -ne 0) {
    throw "安装 PyTorch (+cu126) 失败（ExitCode=$LASTEXITCODE）。"
}

if (Test-Path (Join-Path $CompanionSrcDir "pyproject.toml")) {
    Write-Host "  关联本书配套公共库 companion_src (免拷贝可编辑模式 --no-deps)..."
    & $UvExe pip install --python $VenvPython --no-deps -e $CompanionSrcDir
}

# 8. 生成一键进入沙盒的局部环境激活脚本 activate_sandbox.ps1 与卸载说明
Write-Host "`n[5/5] 生成一键局部激活脚本 activate_sandbox.ps1..." -ForegroundColor Yellow
$ActivateScriptPath = Join-Path $SandboxRoot "activate_sandbox.ps1"
$ActivateContent = @"
# ==============================================================================
# 具身智能 Windows 11 零污染 GPU 算力沙盒局部会话激活脚本
# 用法（在当前 PowerShell 窗口中点源加载，关闭窗口即彻底恢复系统原状）：
#   . "$ActivateScriptPath"
# ==============================================================================
`$SandboxRoot = Split-Path -Parent `$MyInvocation.MyCommand.Definition

`$env:UV_CACHE_DIR          = Join-Path `$SandboxRoot ".uv_cache"
`$env:UV_PYTHON_INSTALL_DIR = Join-Path `$SandboxRoot ".python_install"
`$env:UV_NO_MODIFY_PATH     = "1"
`$env:PIP_CACHE_DIR         = Join-Path `$SandboxRoot ".pip_cache"
`$env:TORCH_HOME            = Join-Path `$SandboxRoot ".torch_cache"
`$env:HF_HOME               = Join-Path `$SandboxRoot ".hf_cache"
`$env:MPLCONFIGDIR          = Join-Path `$SandboxRoot ".tmp\matplotlib"
`$env:TEMP                  = Join-Path `$SandboxRoot ".tmp"
`$env:TMP                   = Join-Path `$SandboxRoot ".tmp"
`$env:PYTHONUTF8            = "1"
`$env:VIRTUAL_ENV           = Join-Path `$SandboxRoot ".venv"
`$env:PATH                  = "`$(Join-Path `$SandboxRoot '.venv\Scripts');`$(Join-Path `$SandboxRoot 'bin');`$env:PATH"

function global:prompt {
    Write-Host "[Win11-GPU-Sandbox]" -NoNewline -ForegroundColor Green
    return "> "
}

Write-Host "已进入零污染 GPU 沙盒: `$SandboxRoot" -ForegroundColor Cyan
Write-Host "提示：关闭此 PowerShell 终端后系统无任何环境变量残留；直接删除 `$SandboxRoot 文件夹即可 100% 无痕卸载！" -ForegroundColor DarkGray
"@

Set-Content -Path $ActivateScriptPath -Value $ActivateContent -Encoding UTF8

$ReadmePath = Join-Path $SandboxRoot "UNINSTALL_README.txt"
$ReadmeContent = @"
【100% 零残留无痕卸载说明】
本文件夹 ($SandboxRoot) 封闭收纳了具身智能训练沙盒的全部文件：
  - bin\uv.exe        : 免安装单文件包管理器
  - .python_install\  : 独立托管的 Python $PythonVersion 解释器
  - .venv\            : 包含 PyTorch (自带局部 cu126 DLL) 与 MuJoCo 的虚拟环境
  - .uv_cache\ 等     : 所有下载与模型权重缓存

本沙盒未写入 Windows 系统注册表、未触碰 C 盘用户 AppData 目录、未开启 WSL2/Hyper-V。
若您不再需要本训练环境，只需关闭沙盒终端，直接在资源管理器中删除本文件夹 ($SandboxRoot)，
即可实现 100% 彻底无痕卸载！
"@
Set-Content -Path $ReadmePath -Value $ReadmeContent -Encoding UTF8

# 运行一次环境体检验证
$CheckScript = Join-Path $CompanionSrcDir "ch01_setup\check_env.py"
if (Test-Path $CheckScript) {
    Write-Host "`n正在运行沙盒首次硬件与精度自检..." -ForegroundColor Cyan
    & $VenvPython $CheckScript
}

Write-Host "`n========================================================================" -ForegroundColor Green
Write-Host "  Windows 11 零污染 GPU 算力沙盒构建成功！" -ForegroundColor Green
Write-Host "  日常激活命令 : . `"$ActivateScriptPath`"" -ForegroundColor Green
Write-Host "  无痕卸载方式 : 直接删除 `"$SandboxRoot`" 整个文件夹即可 100% 零残留卸载！" -ForegroundColor Yellow
Write-Host "========================================================================" -ForegroundColor Green
