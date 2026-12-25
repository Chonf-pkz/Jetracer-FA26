param(
    [ValidatePattern('^[a-zA-Z0-9][a-zA-Z0-9._@:%\[\]-]*$')]
    [string]$JetsonHost = 'jetson@jetracer-5',
    [string]$OutputDirectory = (Join-Path $env:USERPROFILE 'Downloads')
)

$ErrorActionPreference = 'Stop'

$remote = @'
from pathlib import Path
import sys
import tarfile

root = Path.home() / "Dekisugi"
dataset_path = Path("dataset/track_lane_dataset/dataset_steering")
locations = (root / dataset_path, root / "mobilenet-real-preview" / dataset_path)
sessions = [path for location in locations for path in location.glob("session_*")
            if path.is_dir()]
if not sessions:
    sys.exit("Khong tim thay session dataset trong Dekisugi.")

# The camera notebook names each session with its capture start timestamp.
session = max(sessions, key=lambda path: (path.name, path.stat().st_mtime_ns))
labels = session / "labels.csv"
if not labels.is_file() or not any(path.is_file() for path in (session / "images").glob("*")):
    sys.exit("Session {} chua co labels.csv va anh. Dung Record roi thu lai.".format(session.name))
with labels.open("rb") as rows:
    rows.readline()
    if not rows.readline().strip():
        sys.exit("Session {} chua co nhan. Dung Record roi thu lai.".format(session.name))

print("Dang tai: " + session.name, file=sys.stderr, flush=True)
with tarfile.open(fileobj=sys.stdout.buffer, mode="w|gz", format=tarfile.PAX_FORMAT) as archive:
    archive.add(str(session), arcname=session.name)
'@

$openssh = (Get-Command ssh.exe -CommandType Application | Select-Object -First 1).Source
New-Item -ItemType Directory -Path $OutputDirectory -Force | Out-Null
$outputPath = (Resolve-Path -LiteralPath $OutputDirectory).Path
$partial = Join-Path $outputPath ('.jetracer5-' + [guid]::NewGuid().ToString('N') + '.part')
$encoded = [Convert]::ToBase64String([Text.Encoding]::UTF8.GetBytes($remote))
$startInfo = New-Object System.Diagnostics.ProcessStartInfo
$startInfo.FileName = $openssh
$startInfo.Arguments = ('-T -o ConnectTimeout=8 {0} "echo {1} | base64 -d | python3 -"' -f $JetsonHost, $encoded)
$startInfo.UseShellExecute = $false
$startInfo.RedirectStandardOutput = $true

try {
    $connection = [System.Diagnostics.Process]::Start($startInfo)
    try {
        $file = [IO.File]::Open($partial, [IO.FileMode]::CreateNew)
        try {
            # Copy bytes directly, including under Windows PowerShell 5.1.
            $connection.StandardOutput.BaseStream.CopyTo($file)
        } finally {
            $file.Dispose()
        }
        $connection.WaitForExit()
        if ($connection.ExitCode -ne 0) {
            throw "Tai dataset that bai qua SSH ($JetsonHost)."
        }
    } finally {
        $connection.Dispose()
    }

    $members = & tar.exe -tzf $partial
    if ($LASTEXITCODE -ne 0) {
        throw 'Goi dataset tai ve bi loi.'
    }
    $labelsMember = @($members | Where-Object { $_ -cmatch '^session_[^/]+/labels\.csv$' })
    $imageMembers = @($members | Where-Object { $_ -cmatch '^session_[^/]+/images/[^/]+$' })
    if ($labelsMember.Count -ne 1 -or $imageMembers.Count -eq 0) {
        throw 'Goi tai ve thieu labels.csv hoac anh cua session.'
    }
    $sessionName = ($labelsMember[0] -split '/')[0]
    $archiveName = 'jetracer5-{0}-{1}.tar.gz' -f $sessionName, (Get-Date -Format 'yyyyMMdd-HHmmss-fff')
    $archivePath = Join-Path $outputPath $archiveName
    Move-Item -LiteralPath $partial -Destination $archivePath
    Write-Host "Da tai $($imageMembers.Count) anh va labels.csv vao $archivePath"
} finally {
    if (Test-Path -LiteralPath $partial) {
        Remove-Item -LiteralPath $partial
    }
}
