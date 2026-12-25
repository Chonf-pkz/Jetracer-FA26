param(
    [string]$JetsonHost = 'jetson@jetracer-2',
    [ValidateRange(1, 1000)][int]$Revision = 7,
    [string]$Desktop = [Environment]::GetFolderPath('Desktop')
)

& {
    $ErrorActionPreference = 'Stop'
    $remote = @'
import hashlib
import json
from pathlib import Path
import re
import sys
from tempfile import TemporaryDirectory
import zipfile

root = Path("/home/jetson/Dekisugi")
requested_revision = int(sys.argv[1])
installed = root / "camera_drive_r5.py"
revision = "missing"
if installed.is_file():
    source = installed.read_text(encoding="utf-8", errors="replace")
    match = re.search(r"\b(?:R5_REVISION|r5_revision)\s*=\s*(\d+)", source)
    revision = match.group(1) if match else "unknown"

seen = []
for folder in sorted((root / "records").glob("camera_only_*"), reverse=True):
    log = folder / "decisions.jsonl"
    try:
        with log.open(encoding="utf-8-sig") as stream:
            first = json.loads(next(stream))
        if not isinstance(first, dict):
            raise ValueError("invalid decision")
    except (OSError, ValueError, StopIteration):
        seen.append(dict(folder=folder.name, state="empty, missing or invalid decisions"))
        continue

    motor = folder / "motor.log"
    run = dict(folder=folder.name, revision=first.get("r5_revision"),
               variant=first.get("variant"), armed=first.get("armed"),
               motor_log=motor.is_file(), speed=first.get("requested_speed_mps"))
    seen.append(run)
    if run["variant"] == "r5" and run["revision"] == requested_revision and run["armed"] is True:
        break
else:
    print(json.dumps(dict(found=False, installed_revision=revision, recent=seen[:8])))
    sys.exit(0)

files = sorted(p for p in folder.iterdir() if p.is_file() and not p.is_symlink())
odom = 0
if motor.is_file():
    with motor.open(encoding="utf-8", errors="replace") as stream:
        odom = sum(line.startswith("R5_ODOM ") for line in stream)
bundle = root / (folder.name + ".zip")
with TemporaryDirectory(prefix=".r5_bundle_", dir=str(root)) as work:
    temporary = Path(work) / bundle.name
    with zipfile.ZipFile(str(temporary), "w", zipfile.ZIP_DEFLATED) as archive:
        for path in files:
            archive.write(str(path), path.name)
    with zipfile.ZipFile(str(temporary)) as archive:
        bad_file = archive.testzip()
        if bad_file is not None:
            raise RuntimeError("ZIP CRC error: " + bad_file)
    temporary.replace(bundle)
digest = hashlib.sha256()
with bundle.open("rb") as stream:
    for data in iter(lambda: stream.read(1024 * 1024), b""):
        digest.update(data)
file_names = {path.name for path in files}
frames = 0
blocked = 0
blocked_pairs = 0
selected_signs = 0
turn_exits = 0
with log.open(encoding="utf-8-sig") as stream:
    for line in stream:
        try:
            row = json.loads(line)
        except ValueError:
            continue
        if not isinstance(row, dict):
            continue
        frames += 1
        selected_signs += bool((row.get("perception") or {}).get("nearest_lane_sign"))
        turn_exits += row.get("status") == "exit_confirmed"
        if row.get("status") != "approach_blocked":
            continue
        blocked += 1
        if any(row.get(prefix + "_image") in file_names
               and row.get(prefix + "_mask") in file_names
               for prefix in ("stop", "event")):
            blocked_pairs += 1
print(json.dumps(dict(found=True, installed_revision=revision, file=bundle.name,
                      frames=frames, odom=odom, speed=run["speed"], blocked=blocked,
                      blocked_pairs=blocked_pairs, selected_signs=selected_signs,
                      turn_exits=turn_exits, sha256=digest.hexdigest())))
'@

    $encoded = [Convert]::ToBase64String([Text.Encoding]::UTF8.GetBytes($remote))
    $result = & ssh.exe $JetsonHost "echo $encoded | base64 -d | python3 - $Revision"
    if ($LASTEXITCODE -ne 0) {
        throw 'Dong goi log tren Jetson that bai. Chua tai tep nao.'
    }
    $info = ($result -join [Environment]::NewLine) | ConvertFrom-Json
    if ($info.found -ne $true) {
        Write-Host "Revision trong camera_drive_r5.py tren Jetson: $($info.installed_revision)"
        if ($info.recent) {
            $info.recent | Format-Table folder,revision,armed,motor_log,speed,state -AutoSize
        }
        Write-Warning "Khong tim thay quyet dinh R5 revision $Revision voi armed=true. Chua tai ZIP."
        return
    }

    $zip = $info.file
    if ($zip -cnotmatch '^camera_only_[0-9]{8}T[0-9]{12}Z\.zip$' -or
        [string]$info.sha256 -cnotmatch '^[a-f0-9]{64}$') {
        throw 'Ten ZIP hoac SHA256 tu Jetson khong hop le.'
    }
    $local = Join-Path $desktop $zip
    $part = "$local.part"
    & scp.exe "$($JetsonHost):/home/jetson/Dekisugi/$zip" $part
    if ($LASTEXITCODE -ne 0) {
        throw 'Tai ZIP that bai.'
    }
    if ((Get-FileHash -LiteralPath $part -Algorithm SHA256).Hash -ine $info.sha256) {
        throw 'SHA256 khong khop. Chay lai lenh de tai ZIP.'
    }
    Move-Item -LiteralPath $part -Destination $local -Force
    Write-Host "Da tai va kiem SHA256: $local"
    Write-Host "Khung: $($info.frames) | Tran lenh: $($info.speed) m/s | Mau odometry: $($info.odom)"
    Write-Host "approach_blocked: $($info.blocked) khung | Anh + mask: $($info.blocked_pairs) cap"
    Write-Host "Khung chon bien trong lan: $($info.selected_signs) | Xac nhan thoat cua: $($info.turn_exits)"
    if ($info.blocked -gt 0 -and $info.blocked_pairs -eq 0) {
        Write-Warning 'ZIP da tai. Luot nay khong co cap anh va mask tai approach_blocked.'
    }
    if ($info.odom -eq 0) {
        Write-Warning 'ZIP da tai nhung motor.log khong co mau R5_ODOM.'
    }
}
