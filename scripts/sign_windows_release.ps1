param(
    [Parameter(Mandatory=$true)][string]$TargetFile,
    [Parameter(Mandatory=$true)][string]$CertThumbprint,
    [string]$TimestampUrl = "http://timestamp.digicert.com"
)
$ErrorActionPreference = "Stop"
if (-not (Test-Path $TargetFile)) {
    throw "Target binary/installer not found: $TargetFile"
}
$signtool = Get-Command signtool.exe -ErrorAction SilentlyContinue
if (-not $signtool) {
    throw "signtool.exe not found on PATH; install Windows SDK Signing Tools."
}
& $signtool.Source sign /sha1 $CertThumbprint /fd SHA256 /tr $TimestampUrl /td SHA256 $TargetFile
if ($LASTEXITCODE -ne 0) {
    throw "Authenticode signing failed with code $LASTEXITCODE"
}
& $signtool.Source verify /pa $TargetFile
