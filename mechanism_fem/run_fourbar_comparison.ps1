param(
    [string]$Out,
    [switch]$SelfTest,
    [string[]]$CaseFile,
    [switch]$SixBar
)

# 构建并运行独立的 FourBarTestMain.cpp 测试主程序。
$msbuild = 'C:\Program Files\Microsoft Visual Studio\2022\Professional\MSBuild\Current\Bin\amd64\MSBuild.exe'
$mklBin = 'C:\Program Files (x86)\Intel\oneAPI\mkl\latest\bin'
$oneapiBin = 'C:\Program Files (x86)\Intel\oneAPI\2026.1\bin'
$project = Join-Path $PSScriptRoot 'FourBarTest.vcxproj'
$program = Join-Path $PSScriptRoot 'build\Release\FourBarTest.exe'
if (-not (Test-Path -LiteralPath $msbuild)) { throw '未找到 MSBuild。' }
if (-not (Test-Path -LiteralPath $mklBin)) { throw '未找到 Intel oneMKL。' }
$buildOutput = & $msbuild $project /p:Configuration=Release /p:Platform=x64 /m /v:q /clp:ErrorsOnly 2>&1
if ($LASTEXITCODE -ne 0) {
    $buildOutput | Write-Output
    exit $LASTEXITCODE
}
$env:PATH = "$oneapiBin;$mklBin;" + $env:PATH
$arguments = @()
if ($Out) { $arguments += $Out }
if ($SelfTest) { $arguments += '--self-test' }
if ($SixBar) { $arguments += '--six' }
foreach ($file in $CaseFile) {
    $arguments += '--case'
    $arguments += (Resolve-Path -LiteralPath $file -ErrorAction Stop).Path
}
& $program @arguments
exit $LASTEXITCODE
