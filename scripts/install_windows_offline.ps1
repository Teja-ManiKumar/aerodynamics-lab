[CmdletBinding()]
param(
    [string]$InstallDir,
    [switch]$PassThru
)

$ErrorActionPreference = 'Stop'

function ConvertTo-HexDigest([byte[]]$Bytes) {
    [BitConverter]::ToString($Bytes).Replace('-', '').ToLowerInvariant()
}

$source = [IO.Path]::GetFullPath($PSScriptRoot)
$manifestBytes = [IO.File]::ReadAllBytes((Join-Path $source 'package_manifest.json'))
$checksumBytes = [IO.File]::ReadAllBytes((Join-Path $source 'SHA256SUMS.txt'))
$utf8 = [Text.UTF8Encoding]::new($false, $true)
$manifest = $utf8.GetString($manifestBytes) | ConvertFrom-Json
if ($manifest.schema_version -cne '1.0' -or $manifest.package_mode -cne 'standalone_offline_desktop' -or
    $manifest.target_platform -cne 'windows' -or $manifest.native_binary_bundled -ne $true -or
    $manifest.native_executable_path -cne 'AerodynamicsLab.exe') {
    throw 'This installer requires a standalone Windows package with its native executable.'
}

$comparison = [StringComparer]::OrdinalIgnoreCase
$checksums = [Collections.Generic.Dictionary[string,string]]::new($comparison)
foreach ($line in $utf8.GetString($checksumBytes).TrimEnd("`r", "`n") -split '\r?\n') {
    if ($line -cnotmatch '^([a-f0-9]{64})  (.+)$') {
        throw 'Invalid SHA256SUMS entry.'
    }
    $checksums.Add($Matches[2], $Matches[1])
}

$paths = [Collections.Generic.HashSet[string]]::new($comparison)
foreach ($entry in $manifest.files) {
    $path = $entry.path
    if ($path -isnot [string] -or $path -match '[\\:*?"<>|\x00-\x1f]' -or
        $path -match '(^|/) *(\/|$)|[. ](/|$)' -or
        $path -in @('package_manifest.json', 'SHA256SUMS.txt') -or
        -not $paths.Add($path)) {
        throw "Invalid or duplicate package path: $path"
    }
    if (-not $checksums.ContainsKey($path) -or $checksums[$path] -cne $entry.sha256) {
        throw "Manifest and SHA256SUMS disagree on $path."
    }
}
if ($paths.Count -ne $manifest.file_count -or $paths.Count -ne $checksums.Count -or
    -not $paths.Contains('AerodynamicsLab.exe') -or
    $checksums['AerodynamicsLab.exe'] -cne $manifest.native_executable_sha256) {
    throw 'Package inventory or executable digest disagrees with the manifest.'
}

if (-not $InstallDir) {
    $hasher = [Security.Cryptography.SHA256]::Create()
    try {
        $digest = ConvertTo-HexDigest ($hasher.ComputeHash($manifestBytes))
    } finally {
        $hasher.Dispose()
    }
    $label = 'release'
    if ($manifest.release_id -cmatch '^[a-zA-Z0-9][a-zA-Z0-9._-]{0,59}$') {
        $label = $manifest.release_id
    }
    $base = Join-Path $env:LOCALAPPDATA 'Programs\AerodynamicsLab'
    $InstallDir = Join-Path $base "$label-$($digest.Substring(0, 16))"
}

$destination = [IO.Path]::GetFullPath($ExecutionContext.SessionState.Path.GetUnresolvedProviderPathFromPSPath($InstallDir))
$destination = $destination.TrimEnd('\', '/')
if ((Test-Path -LiteralPath $destination) -or
    $destination.StartsWith("$source\", [StringComparison]::OrdinalIgnoreCase)) {
    throw "Choose a new installation directory outside the extracted package: $destination"
}
$parent = [IO.Path]::GetDirectoryName($destination)
if (-not $parent) {
    throw 'The installation directory must have a parent directory.'
}

# Keep the verified copy on the destination volume so publication is a single directory move.
$stage = Join-Path $parent ".aerolab-install-$([Guid]::NewGuid().ToString('N'))"
$hasher = [Security.Cryptography.SHA256]::Create()
try {
    [IO.Directory]::CreateDirectory($stage) | Out-Null
    foreach ($entry in $manifest.files) {
        $from = Join-Path $source $entry.path
        $to = Join-Path $stage $entry.path
        [IO.Directory]::CreateDirectory([IO.Path]::GetDirectoryName($to)) | Out-Null
        [IO.File]::Copy($from, $to)
        $stream = [IO.File]::OpenRead($to)
        try {
            $digest = ConvertTo-HexDigest ($hasher.ComputeHash($stream))
        } finally {
            $stream.Dispose()
        }
        if ($digest -cne $entry.sha256) {
            throw "Package checksum mismatch: $($entry.path)"
        }
    }
    [IO.File]::WriteAllBytes((Join-Path $stage 'package_manifest.json'), $manifestBytes)
    [IO.File]::WriteAllBytes((Join-Path $stage 'SHA256SUMS.txt'), $checksumBytes)
    [IO.Directory]::Move($stage, $destination)
} finally {
    $hasher.Dispose()
    if ([IO.Directory]::Exists($stage)) {
        Remove-Item -LiteralPath $stage -Recurse -Force
    }
}

if ($PassThru) {
    Write-Output $destination
} else {
    Write-Host "Installed Aerodynamics Lab offline to $destination"
}
