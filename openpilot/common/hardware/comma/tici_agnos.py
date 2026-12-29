"""C3 app updates, legacy transition and official AGNOS deployment contract."""
import argparse
import hashlib
import json
import os
import re
import subprocess
import stat
from pathlib import Path
from urllib.parse import urlsplit

DEVICE_MODEL = Path('/sys/firmware/devicetree/base/model')
OS_VERSION = Path('/VERSION')
REQUIRED_MODEL = 'comma tici'
UPDATE_BRANCH = 'test/lrmaster-SP-tici-flexraylog-v2-wip'
APP_ROOT = Path(__file__).resolve().parents[4]
MINIMUM_VERSION = (20, 5, 5)
OFFICIAL_MANIFEST = "openpilot/common/hardware/comma/agnos_tici.json"
LEGACY_MANIFEST = "openpilot/common/hardware/comma/agnos.json"
# Release-to-manifest binding; add reviewed future releases with their deployment.
OFFICIAL_RELEASES = {"20.8-sunnypilot.2": "5e2340b67f2e4703a902b9c2087d63c67bd01d4890f14f15ae4f4f5019ab54f4"}
NVME_UNIT = Path('/etc/systemd/system/mount-nvme.service')
SAVED_NVME_UNIT = Path('/data/etc/systemd/system/mount-nvme.service')
APP_ENTRYPOINTS = (
  'launch_openpilot.sh', 'launch_env.sh', 'launch_chffrplus.sh', 'tools/op.sh',
  'openpilot/common/hardware/comma/starpilot_agnos.py',
  'openpilot/common/hardware/comma/tici_agnos.py',
  'openpilot/common/hardware/comma/agnos.py', 'openpilot/system/updated/updated.py',
)
# The matching C3 firmware chain, not the C3X/C4 ABL from the generic manifest.
C3_BOOTCHAIN = {
  'xbl': 'effa23294138e2297b85a5b482a885184c437b5ab25d74f2a62d4fce4e68f63b',
  'xbl_config': '63d019efed684601f145ef37628e62c8da73f5053a8e51d7de09e72b8b11f97c',
  'abl': '32a2174b5f764e95dfc54cf358ba01752943b1b3b90e626149c3da7d5f1830b6',
  'aop': '21370172e590bd4ea907a558bcd6df20dc7a6c7d38b8e62fdde18f4a512ba9e9',
  'devcfg': 'd7d7e52963bbedbbf8a7e66847579ca106a0a729ce2cf60f4b8d8ea4b535d620',
}


def version_tuple(version: str) -> tuple[int, ...]:
  match = re.fullmatch(r'(\d+\.\d+(?:\.\d+)*)(?:[-a-zA-Z][a-zA-Z0-9_.-]*)?', version)
  if not match:
    raise RuntimeError(f'Invalid AGNOS version: {version!r}')
  parts = tuple(map(int, match[1].split('.')))
  return parts + (0,) * max(0, 3 - len(parts))


def target_version(root: Path = APP_ROOT) -> str:
  # Read the literal deployment setting without executing candidate shell code.
  values = re.findall(r'^export AGNOS_VERSION="([^"\n]+)"$', (root / 'launch_env.sh').read_text(), re.MULTILINE)
  if len(values) != 1 or version_tuple(values[0]) < MINIMUM_VERSION:
    raise RuntimeError('A single supported AGNOS_VERSION is required in launch_env.sh')
  return values[0]


def manifest_path(root: Path = APP_ROOT) -> Path:
  version = target_version(root)
  relative = OFFICIAL_MANIFEST if version in OFFICIAL_RELEASES or '-sunnypilot' in version else LEGACY_MANIFEST
  return root / relative


def manifest_fingerprint(update: list) -> str:
  return hashlib.sha256(json.dumps(update, sort_keys=True, separators=(',', ':')).encode()).hexdigest()


def require_supported_device() -> None:
  model = DEVICE_MODEL.read_text().rstrip('\x00\r\n')
  if model != REQUIRED_MODEL:
    raise RuntimeError(f'This branch requires {REQUIRED_MODEL}; detected {model!r}')
  version = OS_VERSION.read_text().strip()
  if version_tuple(version) < MINIMUM_VERSION:
    raise RuntimeError('This port requires AGNOS 20.5.5 or newer; the legacy 12.8 branch is separate')


def supports_tici_onroad(channel: str, channel_type: str) -> bool:
  if channel != UPDATE_BRANCH:
    return channel_type == 'tici'
  try:
    require_supported_device()
    return OS_VERSION.read_text().strip() == target_version()
  except (OSError, RuntimeError):
    return False


def validate_partition(partition: dict) -> None:
  name = partition.get('name')
  if name not in (*C3_BOOTCHAIN, 'boot', 'system') or partition.get('has_ab') is not True:
    raise RuntimeError('Only the seven C3 A/B partitions may be updated')
  if type(partition.get('size')) is not int or partition['size'] <= 0:
    raise RuntimeError('Invalid AGNOS partition size')
  if type(partition.get('sparse')) is not bool or type(partition.get('full_check')) is not bool:
    raise RuntimeError('Invalid AGNOS image format')
  for field in ('hash', 'hash_raw'):
    if not isinstance(partition.get(field), str) or not re.fullmatch('[0-9a-f]{64}', partition[field]):
      raise RuntimeError('A complete SHA256 is required for every AGNOS image')
  if name in C3_BOOTCHAIN and partition['hash_raw'] != C3_BOOTCHAIN[name]:
    raise RuntimeError(f'Unverified C3 boot chain: {name}')
  if not partition['sparse'] and partition['hash'] != partition['hash_raw']:
    raise RuntimeError('Non-sparse image hashes must agree')
  fallback = partition.get('fallback_urls', [])
  if not isinstance(fallback, list):
    raise RuntimeError('Invalid AGNOS fallback URLs')
  urls = [partition.get('url'), *fallback]
  if not urls or not all(isinstance(url, str) for url in urls):
    raise RuntimeError('Invalid AGNOS image URLs')
  for url in urls:
    parsed = urlsplit(url)
    allowed = parsed.hostname in ('files.firestar.link', 'files-east.firestar.link')
    if name in C3_BOOTCHAIN:
      allowed |= parsed.hostname == 'commadist.azureedge.net'
    else:
      allowed |= parsed.hostname == 'huggingface.co' and parsed.path.startswith('/buckets/StarPilot-Driving/StarPilot-Resources/resolve/agnos/')
    official = parsed.hostname == 'huggingface.co' and parsed.path.startswith('/sunnypilot/agnos/resolve/main/')
    allowed |= official
    if parsed.scheme != 'https' or parsed.username or parsed.password or not allowed:
      raise RuntimeError('An approved C3 AGNOS image source is required')
    image_name = "boot_tici" if official and name == "boot" else name
    if not parsed.path.endswith(f"/{image_name}-{partition['hash_raw']}.img.xz"):
      raise RuntimeError('The AGNOS image URL and hash do not match')


def validate_manifest(update: list, version: str) -> None:
  if not isinstance(update, list) or len(update) != 7 or not all(isinstance(p, dict) for p in update):
    raise RuntimeError('A complete C3 AGNOS manifest is required')
  for partition in update:
    validate_partition(partition)
  if {p.get('name') for p in update} != {*C3_BOOTCHAIN, 'boot', 'system'}:
    raise RuntimeError('Duplicate or missing C3 AGNOS partitions')
  if '-sunnypilot' in version:
    expected = OFFICIAL_RELEASES.get(version)
    if expected is None or manifest_fingerprint(update) != expected:
      raise RuntimeError('Unreviewed or mismatched official C3 release manifest')
    return
  system = next(p for p in update if p['name'] == 'system')
  if f'/agnos/{version}/system-' not in urlsplit(system['url']).path:
    raise RuntimeError('AGNOS_VERSION and the StarPilot system image release differ')


def require_app_update(current: Path, candidate: Path) -> None:
  # App implementation files are allowed to evolve. Check the deployment
  # contract rather than requiring the entire updater/CLI to remain byte-identical.
  for root in (current, candidate):
    for relative in APP_ENTRYPOINTS:
      path = root / relative
      if path.is_symlink() or not path.is_file():
        raise RuntimeError(f'Invalid app update entry point: {relative}')
    for relative in ('launch_openpilot.sh', 'launch_chffrplus.sh'):
      if not os.access(root / relative, os.X_OK):
        raise RuntimeError(f'App update entry point is not executable: {relative}')
  manifest = manifest_path(candidate)
  if manifest.is_symlink():
    raise RuntimeError('The C3 AGNOS manifest must be a regular file')
  validate_manifest(json.loads(manifest.read_text()), target_version(candidate))


def require_inactive_slot(slot: int, partition: dict | None = None) -> None:
  require_supported_device()
  active = subprocess.check_output(['abctl', '--boot_slot'], encoding='utf8').strip()
  if active not in ('_a', '_b') or slot not in (0, 1) or ('_a', '_b')[slot] == active:
    raise RuntimeError('AGNOS writes and activation must target the inactive slot')
  if partition is not None:
    validate_partition(partition)
    path = Path(f"/dev/disk/by-partlabel/{partition['name']}{('_a', '_b')[slot]}")
    size = int(subprocess.check_output(['blockdev', '--getsize64', str(path)], encoding='utf8'))
    required = partition['size'] + (0 if partition['full_check'] else 64)
    if size < required:
      raise RuntimeError('AGNOS image exceeds the target partition')
    mounted = subprocess.run(['findmnt', '-rn', '-S', str(path.resolve())], capture_output=True, check=False)
    if mounted.returncode != 1:
      raise RuntimeError('Cannot update a mounted partition or verify its mount state')


def trusted_nvme_unit(path: Path) -> Path:
  resolved = path.resolve(strict=True)
  info = resolved.stat()
  if not stat.S_ISREG(info.st_mode) or info.st_uid != 0 or (info.st_mode & 0o022):
    raise RuntimeError('NVMe mount configuration must be a root-owned, protected regular file')
  return resolved


def preserve_nvme_mount() -> None:
  if NVME_UNIT.is_file():
    source = trusted_nvme_unit(NVME_UNIT)
    if source != SAVED_NVME_UNIT.resolve():
      subprocess.run(['sudo', '-n', 'install', '-D', '-o', 'root', '-g', 'root', '-m', '0644',
                      str(source), str(SAVED_NVME_UNIT)], check=True)


def restore_nvme_mount() -> bool:
  if not SAVED_NVME_UNIT.is_file():
    return True  # No configured SSD; do not invent a disk or mount policy.
  try:
    saved = trusted_nvme_unit(SAVED_NVME_UNIT)
    if not NVME_UNIT.is_file():
      subprocess.run(['sudo', '-n', 'systemctl', 'link', '--runtime', str(saved)], check=True)
      subprocess.run(['sudo', '-n', 'systemctl', 'daemon-reload'], check=True)
    if subprocess.run(['mountpoint', '-q', '/data/media'], check=False).returncode:
      subprocess.run(['sudo', '-n', 'systemctl', 'start', 'mount-nvme.service'], check=True)
    if subprocess.run(['mountpoint', '-q', '/data/media'], check=False).returncode:
      raise RuntimeError('The configured NVMe did not mount at /data/media')
    return True
  except (OSError, RuntimeError, subprocess.CalledProcessError) as exc:
    print(f'NVMe media mount warning: {exc}', flush=True)
    return False  # Optional storage must not block vehicle software startup.


def main():
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument('--app-update', nargs=2, type=Path, metavar=('CURRENT', 'CANDIDATE'))
  parser.add_argument('--restore-nvme', action='store_true')
  parser.add_argument('--manifest', action='store_true', help='Print this checkout deployment manifest')
  args = parser.parse_args()
  try:
    require_supported_device()
    if args.manifest:
      print(manifest_path())
    if args.restore_nvme:
      restore_nvme_mount()
    if args.app_update:
      require_app_update(*args.app_update)
  except (OSError, RuntimeError, ValueError) as exc:
    parser.exit(1, f'{exc}\n')


if __name__ == '__main__':
  main()
