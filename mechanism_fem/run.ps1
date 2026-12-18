param(
    [string]$ModelPath,
    [switch]$Batch
)

$msbuild = 'C:\Program Files\Microsoft Visual Studio\2022\Professional\MSBuild\Current\Bin\amd64\MSBuild.exe'
$mklBin = 'C:\Program Files (x86)\Intel\oneAPI\mkl\latest\bin'
$oneapiBin = 'C:\Program Files (x86)\Intel\oneAPI\2026.1\bin'
$project = Join-Path $PSScriptRoot 'MechanismAnalysis.vcxproj'
$program = Join-Path $PSScriptRoot 'build\Release\mechanism_tests.exe'

if (-not (Test-Path -LiteralPath $msbuild)) { throw '未找到编译工具 MSBuild。' }
if (-not (Test-Path -LiteralPath $mklBin)) { throw '未找到数值计算库 oneMKL。' }
$buildOutput = & $msbuild $project /p:Configuration=Release /p:Platform=x64 /m /v:q /clp:ErrorsOnly 2>&1
if ($LASTEXITCODE -ne 0) {
    $buildOutput | Write-Output
    exit $LASTEXITCODE
}
$env:PATH = "$oneapiBin;$mklBin;" + $env:PATH
if ($ModelPath) {
    $resolved = (Resolve-Path -LiteralPath $ModelPath).Path
    if ($Batch) { & $program --batch $resolved }
    else { & $program $resolved }
} else {
    & $program
}
exit $LASTEXITCODE

