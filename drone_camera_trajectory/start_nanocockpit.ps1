param([string]$DroneHost = "192.168.4.1")
$ErrorActionPreference = "Stop"
Set-Location -LiteralPath $PSScriptRoot
if (-not (Test-Path -LiteralPath "vendor/nanocockpit/aideck_cpx_streamer/cpx/streamer.py")) {
    python -B install_nanocockpit.py
    if ($LASTEXITCODE -ne 0) { throw "Instala el receptor con conexion a Internet y vuelve a ejecutar." }
}
python -B nanocockpit_viewer.py --host $DroneHost --fps 30 --ev 0.5
