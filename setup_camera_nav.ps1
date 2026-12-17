# カメラ誘導用の Python 環境と人検出モデルを用意する。
param([string]$PythonExe = 'python')
$ErrorActionPreference = 'Stop'
Set-Location -LiteralPath $PSScriptRoot
$venvPython = Join-Path $PSScriptRoot '.venv\Scripts\python.exe'
if (-not (Test-Path -LiteralPath $venvPython)) {
    & $PythonExe -m venv (Join-Path $PSScriptRoot '.venv')
    if ($LASTEXITCODE -ne 0) { throw 'Python の仮想環境を作成できませんでした。' }
}
& $venvPython -m pip install -r (Join-Path $PSScriptRoot 'requirements-camera.txt')
if ($LASTEXITCODE -ne 0) { throw 'ライブラリを導入できませんでした。' }

# YOLOX-Tiny（Apache-2.0、約20 MB）
$models = Join-Path $PSScriptRoot 'camera_nav\models'
$model = Join-Path $models 'yolox_tiny.onnx'
$expected = '427cc366d34e27ff7a03e2899b5e3671425c262ea2291f88bb942bc1cc70b0f7'
New-Item -ItemType Directory -Path $models -Force | Out-Null
if (-not (Test-Path -LiteralPath $model)) {
    $ProgressPreference = 'SilentlyContinue'
    $download = Join-Path $models 'yolox_tiny.download'
    Invoke-WebRequest -UseBasicParsing -Uri 'https://github.com/Megvii-BaseDetection/YOLOX/releases/download/0.1.1rc0/yolox_tiny.onnx' -OutFile $download
    if ((Get-FileHash -LiteralPath $download -Algorithm SHA256).Hash.ToLowerInvariant() -ne $expected) {
        throw 'モデルのハッシュが一致しません。ダウンロードしたファイルは使わないでください。'
    }
    Move-Item -LiteralPath $download -Destination $model
}
if ((Get-FileHash -LiteralPath $model -Algorithm SHA256).Hash.ToLowerInvariant() -ne $expected) {
    throw '既存のモデルのハッシュが一致しません。'
}
Write-Host '準備ができました。「カメラ誘導.cmd」で起動します。'
