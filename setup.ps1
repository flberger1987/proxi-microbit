# Project-local bootstrap for x64 Windows. No administrator access needed.
$ErrorActionPreference = 'Stop'
Set-Location $PSScriptRoot
function Invoke-ProxiTool([string]$Tool, [string[]]$Arguments) {
    & $Tool @Arguments
    if ($LASTEXITCODE -ne 0) { throw "$Tool failed with code $LASTEXITCODE" }
}
$uv = (Get-Command uv.exe -ErrorAction SilentlyContinue).Source
if (!$uv) {
    $uv = Join-Path $PWD '.tooling\uv.exe'
    if (!(Test-Path $uv)) {
        $tmp = Join-Path ([System.IO.Path]::GetTempPath()) ([guid]::NewGuid().ToString())
        New-Item -ItemType Directory -Path $tmp | Out-Null
        New-Item -ItemType Directory -Force -Path .tooling | Out-Null
        try {
            $archive = Join-Path $tmp 'uv.zip'
            Invoke-WebRequest -UseBasicParsing 'https://github.com/astral-sh/uv/releases/download/0.13.5/uv-x86_64-pc-windows-msvc.zip' -OutFile $archive
            if ((Get-FileHash $archive -Algorithm SHA256).Hash -ne 'a38b8d1902b7cfbc76b423ba1bb456f623f42064cdc72628b6075b89afd1019a') {throw 'uv checksum mismatch'}
            Expand-Archive -Path $archive -DestinationPath $tmp
            Copy-Item (Join-Path $tmp 'uv.exe') $uv
        } finally { Remove-Item -LiteralPath $tmp -Recurse -Force }
    }
}
$py = Join-Path $PWD '.venv\Scripts\python.exe'
if (!(Test-Path $py)) { Invoke-ProxiTool $uv @('venv','--python','3.12','.venv') }
Invoke-ProxiTool $py @('-c','import sys; assert sys.version_info[:2]==(3,12)')
Invoke-ProxiTool $uv @('pip','install','--python',$py,'-r','packaging/requirements.txt','-r','tests/requirements.txt')
Invoke-ProxiTool $py @('tools/native.py')
Write-Host 'Ready. Run start_dashboard.bat'
