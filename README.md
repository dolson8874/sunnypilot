# 🔐 Safety & Legal Disclaimer
 This repository is for research and development only.
 Use in live vehicles must comply with local laws and safety standards.
 Any damage or consequences are at the user’s responsibility.

<br><br>
# 🚘 This repository adds LAND ROVER vehicles to sunnypilot.

This README describes **`test/lrmaster-SP-tici-flexraylog-v2-wip`**, the C3 branch for standalone FlexRay capture, based on `test/lrmaster-SP-tici-wip`.

The C3 uses **official sunnypilot AGNOS `20.8-sunnypilot.2`**, with the C3 support from [sunnypilot PR #2222](https://github.com/sunnypilot/sunnypilot/pull/2222). Installing the StarPilot application is unnecessary. This branch retains its Land Rover integration, FlexRay capture, MADS and custom Panda safety rules; it does not replace these with upstream submodule pins.

### Upstream integration baseline

This WIP integrates sunnypilot master `1f7b11eafae9` (openpilot **1.0**, sunnypilot **2026.003.000**). Land Rover DBCs, MADS behavior, steering limits and branch-specific logging remain enabled. App and submodule commits must be updated together; rebuild the Python environment and native components for the new `raylib_nb` UI and messaging APIs before testing. Native and host checks do not establish vehicle compatibility.

The C3 port uses the **official C3 `agnos_tici.json` manifest** and retains F4 support. It does not use the generic C3X/C4 boot chain or modify the separate AGNOS 12.8 branch. Actual C3 OS, camera, USB and steering operation with openpilot 1.0 still require device validation.

### First install on comma three

Keep the device powered with the vehicle cable disconnected while preparing the app and checking the first boot.

#### 1. Check the C3 base operating system

For an existing C3 with a compatible AGNOS 20.5.5 or newer environment (including an existing StarPilot 20.8.3 installation), the app downloads and verifies the official C3 OS. Installing a separate StarPilot application is unnecessary. This transition is not an installer for an old AGNOS 12.8 userspace; prepare a compatible base environment first. Check the installed OS:

```sh
cat /VERSION
```

The launcher checks the C3 model, then compares this value with `AGNOS_VERSION` in `launch_env.sh`. The current target is `20.8-sunnypilot.2`. Future reviewed releases update the app deployment and its matching manifest together. A mismatch opens the OS update screen before manager or driving processes start. Images are written to the inactive slot; full readback must pass before activation. Keep reliable power and Wi-Fi available until reboot and verification finish.

#### 2. Download and activate sunnypilot

Clone to a separate directory and verify the checkout before moving the active app:

```sh
GIT_LFS_SKIP_SMUDGE=1 git clone --recurse-submodules --branch test/lrmaster-SP-tici-flexraylog-v2-wip \
  https://github.com/dolson8874/sunnypilot.git /data/openpilot-tici-flexraylog-v2-wip &&
cd /data/openpilot-tici-flexraylog-v2-wip &&
python3 openpilot/common/hardware/comma/tici_agnos.py &&
./tools/lfs.sh pull &&
git submodule status --recursive
```

The submodule status lines should begin with a space, indicating the recorded commits are checked out. Before installing the new checkout at `/data/openpilot`, back up the current app path and startup script:

```sh
(
  set -e
  cd /data
  test -x openpilot-tici-flexraylog-v2-wip/launch_openpilot.sh
  backup=$(mktemp -d /data/sunnypilot-backup.XXXXXX)
  if [ -e continue.sh ] || [ -L continue.sh ]; then
    cp -a -- continue.sh "$backup/continue.sh"
  fi
  if [ -e openpilot ] || [ -L openpilot ]; then
    mv -T -- openpilot "$backup/openpilot"
  fi
  if ! mv -T -- openpilot-tici-flexraylog-v2-wip openpilot; then
    if [ -e "$backup/openpilot" ] || [ -L "$backup/openpilot" ]; then
      mv -T -- "$backup/openpilot" openpilot
    fi
    exit 1
  fi
  printf 'Previous app and startup script backup: %s\n' "$backup"
)
```

Keep the printed backup path. The active app now lives at `/data/openpilot`.

#### 3. Check the boot script and first start

AGNOS runs `/data/continue.sh`. A standard script should contain:

```bash
#!/usr/bin/env bash
set -e
cd /data/openpilot
exec ./launch_openpilot.sh
```

If an existing script already starts the app this way, keep it. If the standard script is missing or points to another directory, save the example as `/data/continue.sh` and run `chmod +x /data/continue.sh`. If your device uses custom A/B slot conditions or test settings, preserve those and change only the applicable app working directory to `/data/openpilot`. An old path in this script can leave the device on the previous app splash screen.

Run `bash -n /data/continue.sh`, then reboot while the vehicle cable is disconnected. The launcher builds the checkout when there is no `prebuilt` marker. Wait for the sunnypilot UI to open. If it stays on the splash, connect over SSH and check the app path, the startup script, and the startup log with `tmux capture-pane -p -t comma -S -100` or `journalctl -u comma.service -b --no-pager`.

On C3, pandad selects the internal DOS USB port and checks the matching firmware signature and protocol. The first bench launch may update the internal Panda firmware. Retain a known-compatible Panda image for rollback as well as the previous app backup.

Optional retained CAN IRQ snapshots are read only while Offroad with a confirmed
idle Panda state. The reader performs one bounded scan, and stops for that USB
session after a timeout or incomplete response. Onroad logs can replay a snapshot
already cached Offroad, with its original observation time, without another USB
query. Normal Panda fault reporting and the existing communication-loss safety
behavior remain active. This isolation addresses a suspected diagnostic/USB
interaction; physical USB recovery still requires device confirmation.

The Panda port now reuses the official sunnypilot F4 RAM/flash/CPU self-tests, clock and ADC checks, DOS fan recovery, and legacy bootstub identification. The DOS relay-pin readback exemption is removed: C3 checks the relay output pins as the official implementation does, allowing one tick for switching and reporting `outputReadback` after two consecutive mismatches. This restores the check; it does not establish that a particular board passes it. Firmware signature and packet checks remain mandatory.

CAN1 stays at **800 kbps**. Land Rover lateral permission reporting, MADS heartbeat handling, the tested F4 Classic CAN queue/overflow fixes, tracked IRQs, and MPU protection remain in place. The health packet layout and version match official sunnypilot; Land Rover's actual lateral permission still uses its existing health field. F4 temperature uses the official stub/encoding and is not an independent temperature measurement. Rebuild the matching Panda firmware and check the board after installation; no automatic fault reset or masking is added.

### What changes when leaving StarPilot AGNOS?

This transition updates both the OS and the app's C3 port. It replaces the
StarPilot-specific camera BPS configuration with the official sunnypilot C3
configuration and adopts the needed HAL, USB, audio and updater changes.
It does not revert Land Rover control, MADS, custom safety, CAN1 at 800kbps,
FlexRay logging or existing storage settings. Shared upstream fixes and
vehicle-specific requirements are reviewed separately; a wholesale reset to
upstream would remove required vehicle integration.

| Existing installation | First transition | Later updates |
| --- | --- | --- |
| This sunnypilot WIP using StarPilot AGNOS 20.8.3 | Update the app with Git once as below, then reboot offroad. The app downloads/verifies the official OS and presents its installer. | Normal Software menu for supported deployments. |
| This WIP already using official sunnypilot AGNOS | Normal Software menu. | Normal Software menu. |
| The separate StarPilot application/repository | Use the separate sunnypilot first-install checkout above; do not pull this branch into a different repository blindly. | Follow this branch's update instructions. |

The old StarPilot-based app checks a different OS manifest. A newer candidate
cannot replace the policy that is already running before that check. The first
manual app update is therefore required for that version; the OS download,
inactive-slot verification and installation are handled by the app afterwards.
No standalone StarPilot app or manual partition-writing command is needed.

### Update an existing C3 checkout

From the already active checkout:

```sh
cd /data/openpilot &&
test "$(git branch --show-current)" = "test/lrmaster-SP-tici-flexraylog-v2-wip" &&
git pull --ff-only --no-recurse-submodules origin test/lrmaster-SP-tici-flexraylog-v2-wip &&
git submodule sync --recursive &&
git submodule update --init --recursive --checkout &&
git log -1 --oneline &&
git submodule status --recursive &&
rm -f -- ./prebuilt
```

If the branch check fails, use the first-install procedure to prepare a separate checkout. A source update on the same active path keeps the boot script in place. For a manual update that changes native code or message schemas, remove the `prebuilt` marker after the update succeeds and reboot while offroad to run the normal build. To build the Panda and pandad targets explicitly, run:

```sh
scons -u -j2 openpilot/selfdrive/pandad/pandad \
  panda/board/obj/panda.bin.signed panda/board/obj/bootstub.panda.bin
```

The software updater stages this branch's app updates in `/data/safe_staging`. Existing `/data/safe_staging_starpilot` files and app backups are preserved; they are not activated or deleted automatically. Ordinary `tools/op.sh` and updater changes no longer have to be byte-identical. Update snapshots omit the disposable Git LFS cache, retain all materialized app files, and require snapshot space plus 2 GiB for the next native build. Failed copies are removed without activating them. Candidate entry points, the C3 firmware chain, HTTPS image sources, image hashes and the version/manifest pairing are checked. When the deployment changes `AGNOS_VERSION`, the updater prepares its matching official C3 images on the inactive slot. Activation is deferred to the next launcher boot and requires full readback. AGNOS 12.8 branches are managed separately.

**First transition from the StarPilot-based updater:** the old running policy rejects the official version/manifest, even if the candidate contains the new policy. With this branch already installed, perform the manual Git update above once while offroad, then reboot. Resolve any reported local changes before updating; do not reset or delete them. Very old installations with the byte-equality policy may use the separate-checkout procedure instead. The first reboot downloads and verifies the official OS on the inactive slot before starting the app. Preserve the previous slot and app backup. After the transition, subsequent supported app/OS updates use the normal Software menu. A newer commit in a branch's history is not an automatically installed intermediate updater.

The active manifest is the [official C3 manifest at merge `8f3e27bd5940`](https://github.com/sunnypilot/sunnypilot/blob/8f3e27bd5940ba82213ffe4ee25d975845e9379a/openpilot/common/hardware/comma/agnos_tici.json). Future reviewed releases update `launch_env.sh`, `agnos_tici.json` and the release/manifest binding in `tici_agnos.py` together. The app reads its checkout's manifest, not an unreviewed live remote manifest. The five C3 bootloader hashes are unchanged from the existing deployment; this is not an OS 12.8 downgrade. `agnos.json` and the `starpilot_agnos.py` compatibility entry point remain only for the legacy transition. They are not the selected official deployment.

After installation, confirm `/VERSION` matches `20.8-sunnypilot.2`, all three cameras and sound work, the expected Panda firmware is loaded, and the existing NVMe media mount is present. PC image/hash and mock checks do not establish successful device boot, onroad operation or steering.
An existing root-owned `mount-nvme.service` is preserved under `/data/etc/systemd/system` before an OS update and linked at runtime on the new OS. The launcher starts it before manager. The app never formats an SSD or invents a mount configuration; optional storage errors are reported without blocking startup.

### Set up an NVMe SSD for C3 logs

On comma three with the compatible C3 AGNOS environment, mount a detected NVMe SSD at `/data/media` to store route logs under `/data/media/0/realdata`. Do the setup over SSH while offroad. Mounting here also changes where the app sees other media data, including downloaded models and maps. Back up any data you need from `/data/media` before mounting the SSD. The internal files stay on the device and reappear when the SSD is unmounted.

#### Check the disk and prepare ext4

```sh
sudo lsblk -o NAME,TYPE,SIZE,MODEL,FSTYPE,MOUNTPOINT
findmnt -n -o SOURCE,TARGET --target /data
findmnt --mountpoint /data/media
systemctl cat comma.service
sudo wipefs -n /dev/nvme0n1
```

Use the size, model, filesystem, and mount points to confirm the NVMe is the intended SSD and that neither it nor any partition on it is in use. If `/data/media` is already a mount point, review that configuration first. Skip formatting when the SSD already has an ext4 filesystem. If it is on a partition, use that partition (for example, `/dev/nvme0n1p1`) in the next section.

**Formatting erases data on the selected disk.** For a new or intentionally erased SSD with no partition table, this example puts ext4 on the whole disk:

```sh
sudo mkfs.ext4 /dev/nvme0n1
```

#### Enable the mount at boot

Set `ssd_dev` to the device holding the ext4 filesystem. The service uses its filesystem UUID and waits up to 60 seconds for the SSD to appear. A missing disk, a mount failure, or a different filesystem already mounted at `/data/media` is reported by systemd.

```sh
(
  set -e
  ssd_dev=/dev/nvme0n1
  test "$(sudo blkid -s TYPE -o value "$ssd_dev")" = ext4
  ssd_uuid=$(sudo blkid -s UUID -o value "$ssd_dev")
  test -n "$ssd_uuid"
  sudo mkdir -p /data/media
  test ! -e /etc/systemd/system/mount-nvme.service
  test ! -L /etc/systemd/system/mount-nvme.service

  sudo mount -o remount,rw /
  trap 'sudo mount -o remount,ro /' EXIT
  sudo tee /etc/systemd/system/mount-nvme.service >/dev/null <<'UNIT'
[Unit]
Description=Mount NVMe SSD for openpilot media
RequiresMountsFor=/data
Before=comma.service

[Service]
Type=oneshot
RemainAfterExit=yes
TimeoutStartSec=65s
Environment=SSD_UUID=REPLACE_WITH_EXT4_UUID
ExecStart=/bin/sh -ec '\
  disk="/dev/disk/by-uuid/$${SSD_UUID}"; \
  if mountpoint -q /data/media; then \
    mounted=$$(findmnt -n -o UUID --mountpoint /data/media); \
    [ "$$mounted" = "$$SSD_UUID" ] || { echo "A different volume is mounted at /data/media" >&2; exit 1; }; \
    exit 0; \
  fi; \
  i=0; \
  until [ -b "$$disk" ]; do \
    [ "$$i" -lt 60 ] || { echo "NVMe SSD did not appear" >&2; exit 1; }; \
    sleep 1; i=$$((i + 1)); \
  done; \
  exec mount -t ext4 -o noatime "$$disk" /data/media'

[Install]
WantedBy=multi-user.target comma.service
UNIT
  sudo sed -i "s/REPLACE_WITH_EXT4_UUID/$ssd_uuid/" /etc/systemd/system/mount-nvme.service
  sudo systemctl daemon-reload
  sudo systemctl enable mount-nvme.service
)
```

For the first mount, exit the app so that no process is writing to the internal media path. On a standard StarPilot installation the launcher is `comma.service`. Start the mount, check the SSD, then create the log directory for the `comma` user before restarting the app:

```sh
sudo systemctl stop comma.service &&
sudo systemctl start mount-nvme.service &&
findmnt --mountpoint /data/media &&
sudo install -d -m 0755 -o comma -g "$(id -gn comma)" /data/media/0 /data/media/0/realdata &&
sudo -u comma test -w /data/media/0/realdata &&
sudo systemctl start comma.service
```

Reboot offroad and run `findmnt --mountpoint /data/media` again to verify the automatic mount. Check failures with `journalctl -u mount-nvme.service -b --no-pager`. To return to internal storage, disable the service and reboot. Temporarily remount `/` read-write for `sudo systemctl disable mount-nvme.service`, then remount it read-only.

### Check an external Red Panda

To check an external Red Panda on a C3, connect it by USB with the vehicle CAN disconnected and run from the app checkout:

```sh
cd /data/openpilot
/usr/local/venv/bin/python3 -m openpilot.selfdrive.pandad.tici_usb_panda_probe
```

The command skips the internal DOS Panda and reports external USB candidates by port, hardware type, and compatibility status. An empty list means no external Panda was enumerated. The probe reads device metadata. The Red Panda firmware signature comparison requires the `panda/board/obj/panda_h7.bin.signed` build target from this checkout.

### Defender FPGA direct JTAG maintenance (C3 WIP)

This implementation is prepared only in `test/lrmaster-SP-tici-flexraylog-v2-wip`.
Open **Settings → Vehicle → FPGA Update**. Connect a **Micro USB
(5-pin) data cable** from the FPGA board to the comma **USB2** port using a
**USB-C to USB-A adapter**. A charge-only cable is insufficient. Press **Start
FPGA update**. It searches for USB for up to three seconds without blocking the
screen. A single board is shown in one confirmation; multiple boards require
explicit selection. After confirmation, one job checks files and current
maintenance conditions, validates the JTAG chain, programs, independently reads
back and verifies the flash, then reboots the FPGA. The selected USB token is
checked again before starting. The update card keeps its USB data-cable route visible,
places the current USB address/description and stage inside the overall progress
bar, and keeps the requested update/result screen open until you leave it.
There is no separate Help or recovery-action button. Missing USB, unreadable identity,
access/claim failures and JTAG failures have distinct diagnostics. Reconnection
does not automatically resume an interrupted flash write.

File integrity and maintenance readiness are separate results. The update does
not gate on the reported voltage or its reception age. `peripheralState`
voltage in **mV** is recorded for information only and does not confirm stable
vehicle power. Keep stable power throughout programming and verification.
Actual Offroad state, stopped control/capture processes and
Panda controls disabled are still required. A failure shows its actual stage
and reason rather than incorrectly asking for the image files again.

C3 voltage/current reporting uses the device hwmon sensor, sampled by a
non-realtime helper thread inside `pandad` at up to 2 Hz. The CAN receive loop
only copies a fresh snapshot; sensor I/O does not run there. Missing, invalid
or 2.5-second-old samples mark `peripheralState` invalid instead of substituting
the DOS ADC as vehicle supply voltage. `pandaStates` retains its original raw
Panda measurements. C4 continues to use its Cuatro Panda measurement path.
Local Linux builds and regression checks passed; actual C3 sensor and device checks remain pending.

After successful readback, reboot and worker exit, the page reports **Written
and verified**. With the vehicle CAN connected and ignition on, choose
**Settings → Device → Exit Always Offroad**. Runtime identity is checked
automatically while parked; driving and engagement are not required. USB-only
operation cannot provide the vehicle CAN runtime identity. The user returns to normal onroad operation; no
Panda safety or power-saving configuration is changed for this check. A new,
consistent CAN1 identity confirms the expected version/build. Missing reception
or a different identity remains an unconfirmed/mismatched result with connection
and offroad retry guidance. It never starts another flash write automatically.
An interrupted or failed write/verify/reboot keeps the recovery latch. Fresh
version reception verifies reported identity, not every vehicle function.

Firmware notices are enabled only for a selected or currently recognized **Defender
on this C3 WIP**. At each actual onroad transition the read-only observer checks
firmware identity on the Defender harness **CAN1**, independently of FlexRay
recording and the legacy `FlexrayDiagnosticBus` value. Two fresh, consistent
identities are required. Observation stops after confirmation or a **10-second**
deadline; it does not keep decoding CAN throughout the drive. No identity is
inferred when reception fails, and the next drive starts a new check.

Known predecessor releases 1.0.0/build1 and 1.1.0/build6 receive an eight-second
onroad information notice directing you to the **Land Rover** menu; driving
warnings take priority. The result is labeled as a drive-start observation with
its age, rather than continuous live version confirmation. Unknown builds need
compatibility confirmation and are not automatically recommended for replacement.
After the actual offroad transition, an unfinished recommendation has a separate
**View / Later** reminder. **View** opens the existing Land Rover settings and
scrolls to its inline FPGA update controls without programming.
A newly checked matching identity or a fresh onroad-confirmed update receipt clears
the reminder. Cached identities never become fresh evidence after a UI restart.
This checks reported identity, not cryptographic proof of the running image.
Other vehicles do not start this observer or receive these notices.

The diagnostic bus selector and automatic continuous CAN statistics decoding
have been removed. Raw CAN `0x1FA` remains in normal route logs, including the
unchanged eight packed statistics pages and firmware record. Offline decoding is
available with `python -m openpilot.system.flexray_logd.diagnostics --bus 1 --rlog PATH`.
The old stored `FlexrayDiagnosticBus` key is retained for compatibility and has
no effect on the automatic drive-start check or capture path. Actual C3 notification
behavior and resource use remain unverified after these changes.

The explicitly confirmed operation follows **prepare → helper/probe → erase →
write → tool verification → independent full readback/byte comparison → reboot
command and local cleanup**. One overall progress bar advances from 0 to 100 once
per manually started job. Its percentage measures seven equally sized work-stage
intervals, not remaining time; a long stage can take much longer than a short one.
Missing or reordered tool output does not rewind it or advance it by elapsed time.
The initial one-byte probe is not counted as full-image verification.

The centered line shows overall progress and the current stage together, with
no repeated stage row below it. An action caption appears only when needed;
completed or historical results do not use a generic onroad-confirmation request. Normal operation
does not repeat power instructions in a second line. On failure, the bar freezes
and identifies the failed operation; a verified write with a reboot failure is
reported separately from a write/readback failure. Tool-local 100% alone never
completes the job. Local 100% requires successful tool execution, exact full-image
readback, the reboot command and cleanup; the UI also waits for its worker to exit
successfully. Actual running firmware still requires onroad CAN confirmation.
When a drive-start CAN check identifies an older supported release, the initial
onroad notice becomes a small persistent update-needed badge. Important driving
alerts and lane editing still take priority; no onroad programming is added.
The USB2 → USB-C/A → Micro USB (5-pin) data-cable route is always visible.
The bar shows the USB address/board description, overall percentage, and actual
helper transfer (Upload), Erase, Write, Verify, full readback or reboot stage.
Failure causes appear automatically without a Help button. Actual readback byte
counts and successful write/readback/reboot call counts remain in the local receipt. Percentages are never converted into invented byte counts.
A failure does not automatically restart the programmer. Old receipts lacking
overall-progress metadata show their phase without a fabricated percentage.
Elapsed time and full diagnostics remain in local receipts/logs.
An old saved result never marks the currently connected board as updated:
**Previous record; current board unconfirmed** identifies an unbound saved result.
**Written and verified** needs the current UI's job, release/receipt match and
uninterrupted unique USB binding. **Update and running firmware confirmed** additionally
requires the corresponding fresh expected CAN observation. Reopening the page,
USB replacement/reconnection or changed release invalidates that UI association;
prior results remain explicitly labeled as history. CAN identity contains no USB
serial and does not attest an arbitrary USB device. There is
no separate update page or recovery-tools menu. On failure, **Retry** reruns the
full update, including programming and independent verification; it can rewrite
the flash even if only the previous boot failed. Internal guarded verify/reboot
commands remain available for maintenance. Same-version reinstall is supported. Tool percentages apply
to individual stages; 100% alone does not mean the entire operation succeeded.

The single **Start update** action works while the comma is **Offroad**.
Onroad attempts only show an instruction to switch Offroad. There is no
vehicle/USB mode selector. Missing CAN, gear, wheel or firmware-identity data
does not block a manual update, including a same-version reinstall.

The worker rechecks actual Offroad state and stopped control/capture processes,
then holds the existing Offroad setting through the operation. It does not
change Panda configuration or automatically return Onroad. USB ownership,
device identity, bundled files and independent image/tool/helper hashes remain
checked. Missing USB, busy interfaces or invalid files produce specific errors.
Keep stable power until verification and FPGA reboot finish. A failed write
requires recovery before normal operation.

After successful write/readback/reboot, use **Settings → Device → Exit Always
Offroad** when ready to return to normal operation and confirm the reported
firmware. Without CAN, completion of flash verification remains recorded while
firmware identity confirmation waits for onroad reception.

During a single update job, the pinned helper is loaded once for the initial
JEDEC probe. Programming with tool verification and the separate readback reuse
that helper, followed by one final FPGA boot. USB/chain and snapshot checks remain
active. Failure, device changes or a new job discard reuse state; no fallback
reload occurs inside a failed job. The tool refuses reused flash access if the
expected v2 helper protocol is missing. Fewer software reconfigurations do not
guarantee a particular number of physical relay clicks or uninterrupted contacts.

Interface **A/JTAG** programs the flash using the selected relay1-v1 SRAM
helper. It holds relay output at 1 and disables FlexRay forwarding and CAN
transmission while loaded. Relay contact behavior and reconfiguration-time I/O
remain unmeasured. The relay0 repeater is retained without automatic fallback.
Interface **B/SPI** is released by the logger and is not an update transport.
CAN1 update traffic, new FPGA protocols and control firmware changes are not added.

The assets and pure verifier live in `opendbc_repo/opendbc/car/landrover/`;
the host worker lives in `openpilot/selfdrive/car/landrover/fpga/`. A SHA-256-pinned
schema-2 BIN bundle and host-configured board/tool/helper profile are
required. No release signature or public key is required. The host pins the
expected image hash, version/build, source identifier, size, part and erase region
from the shared release independently of the neighboring manifest. This verifies
file integrity, not publisher authentication. The default firmware file is
**2.0.0/build 6**, source `27b2d23e017c3d4d175a5578bd6331f9b8cf3dd0`,
BIN 1,460,968 bytes, SHA-256
`1f9c119464004828460cd3b141cb38f7d6ece7a4f27140709ae63287f688c370`.
The FPGA owner's source is local-only. This build adds the bounded vehicle
hands-on warning test and retains existing steering, ACC, logging and wire formats.

While **Offroad**, open **Settings → Vehicle → Land Rover → FPGA Update** and
select **Build 6 (default / restore)** or **Build 10 (counter trial, FlexRay logging)**,
then **Start update**. Build6 is both the default and the manual restoration image.
The confirmed file/USB board is frozen for erase, write, verify, readback and reboot.
Both choices use independently pinned hashes and an exclusive erase end of 0x170000.
This is an explicit single-image rewrite, not an automatic rollback or boot-slot switch.

Build9 is removed from the selectable releases and its bundle is removed from
this tree. Retired build3/4/5/7/9 saved choices, including the old build5 restore
token, resolve read-only to build6. File selection and migration never start
programming. Old job IDs cannot silently program a different image. Fresh
CAN1 identity is required for runtime confirmation; USB/readback or a saved
result alone is insufficient.

The legacy twelve manual warning tests are retired in the current host.
Saved menu heartbeats, request numbers and old executable Params cannot start
an old test or arm a new runtime/ADAS feature. The normal25Hz HUD sender remains;
its unused warning fields return to legacy idle, with the FPGA's existing lease
as the loss-of-input bound. Existing build6/build10 images, identification,
raw recording/diagnostics and firmware selection are preserved.

The Land Rover menu offers only the two C1 icon candidates, currently disabled
pending a reviewed firmware identity and command layout. It does not send the
old twelve commands or substitute M70. No sunnylink command, steering/ACC
activation, or Panda mode switch is added.
Local software checks have passed; actual C3 device/flash tests are pending. The tool is statically
linked and ships with its sources/licenses; no Windows or target-side build is
needed. Its initial A/JTAG clock is 1 MHz; B/SPI logging remains 7.5 MHz.
The reported board product is flexrayGateway; PCB revision remains unknown.

Target: **xa7s50csga324-1Q / MT25QL128 (16 MiB), SPIx4 boot**, image offset zero.
The present backend candidate uses x1 flash writes, separately from SPIx4 boot.
Only the host-pinned/profile-configured erase region is allowed. Single-image writes
have no A/B rollback or resume guarantee. Interruption may require JTAG
reprogramming from the beginning. A durable maintenance marker prevents an
automatic return to onroad while flash verification is incomplete. After write,
independent readback and reboot, Offroad remains selected. Return to onroad
to confirm the expected firmware from fresh CAN identity records. Local bounded
status/last-result records and USB failure evidence are kept under
`/data/fpga_updates/defender/`. The page keeps the primary action visible and
shows detailed tool output and cable instructions separately.
Hardware validation, full application and ARM builds remain pending.

### KA4 CAN FD bench setup on C3

For a compatible Kia Carnival KA4 with Smart Cruise Control, select **Kia Carnival 2022-24** in Vehicle settings, connect a compatible external Red Panda, and reboot offroad. Use the connector specified for your market and variant. The catalog lists Hyundai A for 2022–24 and Hyundai K for the 2023 China-only entry. Confirm the exact model and harness before connecting vehicle CAN. The menu entry uses the `KIA_CARNIVAL_4TH_GEN` platform. Newer or facelift/HEV variants need separate identification.

In this mode the Red Panda is the sole vehicle CAN interface and `pandad` uses the existing Hyundai CAN FD safety mode. The internal DOS Panda stays silent and handles the C3 fan and camera IR. If the external Panda is missing or does not match the H7 firmware and protocol, the app waits for a compatible board. A lost CAN Panda session requires an offroad restart. To return to the internal Panda, clear the KA4 selection and reboot offroad. External firmware is checked at startup. Firmware preparation for the external Red Panda is separate from connecting it.

With ignition detected and onroad initialization complete, `pandad` applies Hyundai CAN FD safety automatically. The rlog reports `KA4 Red Panda: Hyundai CAN FD safety active` after the Panda reports the expected safety model and parameter. A safety write or verification failure ends the session and requires an offroad restart.

This path requires hardware bench validation with a CAN FD-capable harness before use on a vehicle.

### CAN logging and branch integration

This branch records physical CAN through pandad and loggerd. The Defender uses Classic CAN on the Panda, including the FPGA link at CAN1 800 kbps. Use the compatible FPGA and harness configuration.

With **Defender explicitly selected in Vehicle settings**, vehicle identification keeps CAN1 on its normal port before VIN/FW queries, including cached starts and reconnects. CAN1 diagnostic requests and OBD multiplexing are excluded; supported CAN0/CAN2 queries and normal CAN reception remain available. Identification waits for Panda's ELM327 normal-mode readback and stops if it cannot confirm the mode. A past automatic Defender identification alone does not enable this policy. RR2017 and other vehicles retain their existing query behavior. This does not change CAN bitrate or Panda firmware.

### FlexRay logging on C3

In **Settings → Vehicle**, **FlexRay recording** defaults to on. After the device goes onroad, including dashcam mode, the standalone collector reads an FT4232H on Interface B at 7.5 MHz. It records sources 4, 5, and 6 through loggerd in the route's rlog. For analysis, open the rlog in [Cabana](openpilot/tools/cabana/README.md) or use its live stream. A raw SPI file is optional and can be enabled with `FLEXRAY_LOG_DIR`.

Enable recording to adjust **FlexRay receive status** and **Skip source 5 recording**. The receive indicator defaults to on and shows frames per second for sources 4 and 6. Skipping source 5 defaults to off and can be changed while offroad. It takes effect the next time capture starts. Physical CAN `0x1FA` is preserved in the ordinary CAN log for offline diagnosis; no continuous automatic diagnostic decoder runs alongside capture.

When a fresh Defender frame requests the OEM steering warning, the C3 road
view shows an amber **Keep your hands on the wheel** banner, labelled
**Vehicle warning candidate**. The runtime `landrover_defender_2023.dbc`
defines these raw FlexRay signals. Capture publishes only a small read-only
snapshot in `flexrayStatus`; it does not add a required vehicle CAN message,
change steering/MADS permissions, or infer physical hand contact or a steering
fault. Missing, expired or invalid input cannot keep the banner active. No
additional warning sound is generated because the OEM audible request remains
unconfirmed.

**Settings → Vehicle → Land Rover → Vehicle warning test** sends a bounded
physical warning request only with fresh exact build6 identity and the parked,
disengaged conditions above. Build5 restoration disables the action. It is not
a UI preview and does not enable steering or cruise control. The existing HUD
counter/cadence and CRC are retained, with only the agreed test fields populated.


On C3, enable **Lead markers** in **Settings → Vehicle** to see a filled green triangle for the Comma model lead and a filled red triangle for the CAN1 radar lead candidate. A matched target has one green-and-red triangle. Distance (m) and longitudinal relative speed (m/s) appear in a fixed readout in the upper-left part of the road view. The radar candidate is selected from the predicted ego path and its own slot history. The camera lead is compared to that candidate for display. Enable **Surrounding radar markers** to show up to four other stable radar candidates as orange triangles, with distance and relative speed alongside each marker when space permits. This display works with stock ACC and is independent of the USB FlexRay recording switch.

The fixed readout uses larger size-48 numbers without source-name labels: the
upper green row is the model and the lower red row is the radar candidate,
matching their marker colors. Radar values include the original slot label
`S00`–`S39`; the model row has no slot label. Slot labels identify publication
slots, not persistent vehicles or the stock ACC target. The fixed radar row uses
a smaller size-30 slot label beside the existing large values. Surrounding
labels include the slot in the same line. Units and signed relative speed remain visible;
missing data is a dash, while a valid zero remains zero. Long values fit within
the existing readout. Surrounding orange marker labels keep their current size.

Defender cruise-setting units are read through the vehicle DBC. Extended CAN1
HUD reports carry H and its display unit in the same CRC-protected frame. Legacy
reports use the latest fresh CAN0 `DisplayUnits` signal as a fallback. A CAN0
unit change immediately recalculates the last H; the next H update corrects it
again, so a brief mixed-unit display is possible during propagation. This is
not a fixed-delay synchronization guarantee. The fallback expires after 0.5 s
without a unit observation; missing units produce the existing unset display,
not an assumed km/h value. Explicitly unknown units in the extended format do
not fall back to CAN0. Unsupported unit formats also leave speed unset. Unknown
reserved extension bits and unit-format changes do not invalidate the fixed
ACC/LKAS core; CRC, counter, freshness and known control-state checks remain.
Bytes 5–7 remain ignored and outside the application CRC coverage. Future fields
must preserve the existing core and CRC contract. Physical wheel speed keeps its
original conversion.

Both cruise speed fields use internal m/s, and the stock setting field uses
km/h. The existing `Use Metric` option independently selects screen units; it
does not determine the vehicle's input unit. No three-percent correction is
applied. Unit changes alone do not request or cancel ACC/LKAS. Extended HUD
firmware requires matching host and Panda receivers before FPGA installation;
the bundled FPGA image has not been changed by this receiver implementation.

Radar markers follow each newly verified scan. A vacant or reinitialized slot removes its old marker, and a reused slot needs fresh consecutive observations. Incomplete scans wait for a valid update instead of implying that the target disappeared. Receive loss is monitored separately using three times the largest of the last 16 consecutive scan intervals, capped at 500 ms after scan publication and 500 ms from each target's original CAN receipt. These are display watchdog limits, not a vehicle specification. Model freshness and the original decoder's scan validation remain unchanged. Distance and speed are the last observed values; the display does not enable radar control or change the standard lead outputs.

The CAN1 radar DBC provides `RadarHeader_192.X16_RAW`, `X17_ALT_RAW` and `X25_ALT_RAW` as overlapping raw views, plus `RadarHeader_191.BIT61_UNKNOWN_RAW`. These fields require further validation and can be inspected with the radar DBC in Cabana. They do not change distance, speed, target selection or vehicle control.

Radar publications now check the observed internal header/slot CRC16, publication
counter echoes, nonzero slot-index count and sequence continuity before they can
refresh the display. Separate M2/M3 host receipt times, all-member completion and
next-header close times are retained. `last_scan_result.closed_ns` is null when
there is no usable closing header, including a timeout or invalid header DLC.
`observed_ns` and `time_kind` distinguish a received next-header boundary from a
timeout or invalid-header observation. These are host timestamps, not sensor
measurement timestamps. CRC failure or an incomplete scan cannot be treated as
an observed empty slot or refresh the last accepted snapshot's deadline.

The existing path/history selector and display watchdog remain in use; no new
200 ms candidate filter or model-based radar ranking is added. Lightweight
`defender_radar_display_diagnostic` log events distinguish decode failures,
observed-empty/occupied/stale states, candidate rank/rejection, selection changes,
numeric model comparison and the final paired flag. Detailed candidate audits
are sampled at most every 100 ms, independently of selector and display refresh.
Version 2 diagnostic events separate the current `decision` from `sampled_audit`,
retaining the sample's own model/publication times and its age. Model-stale hiding
and same-slot display recovery have separate timestamped transitions; they do not
imply physical disappearance or a new radar track. The last valid selected slot
is retained separately. Summaries run in the reporting worker, at most once per
second when state changes and once per ten seconds when steady, with at most
eight candidate details and sixteen recent display transitions. History eviction
and reporting gaps are explicit; reporting attempts are not logging acknowledgements. Original
CAN permits full offline reconstruction. This does not populate standard radar
tracks, replace the vision lead, or enable longitudinal control. Local regression
and UI checks passed; actual device-load and vehicle checks remain pending.

The read-only marker CAN observer runs in a separate interpreter with normal
scheduling and the background CPU mask captured before UI renderer pinning.
Ordered CAN fragments are assembled there; a private socketpair permits only
one pending observer snapshot. Slow UI consumption coalesces snapshots without
blocking CAN reception. Observer input already older than the existing 500 ms
maximum display lifetime is skipped with explicit counts and an assembly/history
reset; fresh complete scans must rebuild continuity. This does not drop original
rlog data or change pandad ownership. Child failure hides expired markers and
retries in the background. Diagnostic formatting and JSON writing remain separate
from CAN assembly; JSON retains process timing, affinity, backlog and IPC counters.
Projection, surrounding-label layout and connector plans are cached only for
unchanged geometry and overlays. Original receipt deadlines, vacancy/reuse,
calibration, viewport and warning guards still apply on every draw. These caches
do not confirm screen presentation or identify a physical vehicle.

Lead markers use larger filled green/model and bright cyan/radar triangles. The selected
radar candidate has a bold slot label next to the marker. When the surrounding
option is enabled, up to four other candidates show only larger orange slot
numbers on dark backgrounds, without triangles or individual distance/speed text.
Slot labels contain two digits without an `S` prefix, including `00`. The fixed
lead distance/speed summary is above the gear display and contains numeric values
only, with model/radar rows distinguished by the same colors. These are read-only
candidates, not confirmed stock ACC target assignments.

**Settings → Vehicle → All radar slot numbers** is a Defender-only analysis
option, off by default and persistent. With lead markers enabled, it attempts to
place orange numbers for all current occupied slots, including unstable slots
and slots excluded by the normal 1.5–100 m range filter. It does not change the
normal radar lead selection. The selected lead slot is not duplicated, and lead
markers, their labels and the numeric panel have priority over surrounding labels.
When no nearby label position fits, the number is omitted with a diagnostic reason.
Off-screen, unprojectable, empty, invalid and stale slots are not presented as
current vehicles. All 40 slot states remain in the diagnostic snapshot; this does
not guarantee 40 simultaneously visible numbers. The ordinary four-slot preference
is preserved and takes effect again when the analysis option is disabled.

Displaced slot numbers can have a thin connector in the same color. The line
links the label to its display anchor; it is not a confirmed physical vehicle
box. Adjacent labels do not need a line. Connector paths are checked after every
label has been placed, and lines crossing lead markers, text, the numeric panel
or protected status/debug regions are omitted without hiding the number. Actual
line endpoints and omission reasons are included in the optional render diagnostic;
existing diagnostic array columns are preserved.

The existing version-2 diagnostic event also carries an optional version-1
`render_diagnostic`. It records completed draw calls, actual text/bounds, omissions,
model times and the cached publication/member2/member3 receipts used for that draw.
The worker's newest accepted publication is separate. Bounded transitions retain
their own values and source receipts; eviction, byte-budget gaps, coalesced draws
and diagnostic failures are explicit. Added diagnostic content is limited to 8 KiB
per report in normal mode and 32 KiB in all-slot mode, using the cloudlog JSON
format, with the existing one-second/ten-second report limits. Older logs without
this field have unknown final draw outcomes. These are not display-present or
sensor acquisition timestamps, and sampled reports do not reconstruct every frame.
Optional diagnostic failures do not stop the display or radar receive worker.

Marker distance and relative-speed numbers follow **Use Metric**: meters and m/s when enabled, feet and mph when disabled; unit text is omitted. Blendful correction readouts use `cm` or `in`. These are display conversions only; radar geometry, target selection, steering calculations and vehicle cruise-input units are unchanged.

### Local UI screen recording on C3

Marker JSON logging is independent of screen recording; see the journal section below.

In **Settings → Vehicle → UI Screen Recording**, select **Off** (default) or **On**. The selected mode persists across reboots and changes without restarting the UI. **On** records whenever the screen is rendering, including offroad menus. The legacy automatic `markers` mode migrates to **Off**; an explicit manual **On** choice is retained. Enabling radar markers does not start video recording. The recording status shows preparation, recording, saving or an error; **Retry** retries a failed recording without changing the stored mode.

Recordings include the rendered markers, values and menus and remain local under `/data/media/0/ui_recordings/`. Onroad recordings use one folder named after the observed loggerd route, for example `0000001f--4ae99f0d31/`, with files such as `0000001f--4ae99f0d31--ui-0000.mp4`. Recording toggles, automatic recovery and UI restarts continue the file numbers in that route folder without replacing existing videos or partial recordings. Before a route is available, capture uses a temporary `drive-<date>-<unique-id>/` folder; when it arrives, the worker finalizes and moves paired files into the route folder. Unpaired files stay protected. Offroad recording keeps separate `offroad-…/` folders. A loggerd route change starts a different folder. Original rlog and camera files stay in their existing locations. The recorder uses unique files, approximately 1280-pixel width with the original aspect ratio, 15 fps and 2 Mbps H.264, split every 60 seconds.

At a 2 GiB recording-directory limit or less than 1 GiB free space, the recorder removes the oldest completed UI recording folders first. The current drive/recording folder, interrupted folders, unrecognized files and legacy flat recordings are protected. If no eligible older folder can free enough space, only UI recording stops; a single current drive can therefore reach the limit. The quota includes metadata. A `.partial.mp4` file is being written or was interrupted; successful finalization removes `.partial` from its name. Fragmented MP4 and atomic JSON replacement limit interruption damage but do not guarantee power-loss recovery.

Every video has a matching `.json` sidecar in the same folder. Existing `drive-*` folders and `ui-*` files remain supported. The `--ui-0000` suffix is a recording file number, not the rlog segment number: each recording timeline is split every 60 seconds from its own first captured frame. JSON records completion, boot identity, capture clock, frame rate, session/segment output indices, bounded source-capture frame runs, duplicated frames, and cumulative worker input/skip/queue-drop counts. Writes occur at segment boundaries in the existing worker, not per frame on the UI thread. An incomplete/missing sidecar or `frame_mapping_complete=false` must not be treated as a complete time map. For local output frame `i`, nominal playback time is `i/fps`; its session position is `(output_index_start+i)/fps`, relative to `session_first_capture_ns`. `frame_runs` gives the actual source UI capture timestamp and distinguishes repeated images. These timestamps precede texture readback and are not camera/radar acquisition times.

`CurrentRoute` is saved as an observation at segment boundaries, not proof of route membership. The filename wall time is not a synchronization anchor. Match boot and log clocks before comparison: Python messaging uses monotonic time while native producers can use boottime. `clock_start`/`clock_end` bracket boottime and realtime samples with monotonic timestamps so offset bounds and changes can be assessed; do not assume these clocks coincide across suspend or reboot. This metadata improves future recordings only and cannot reconstruct timing missing from older videos.

The UI does not wait for the recording queue or encoder shutdown. Encoder open/failure/close records include monotonic nanoseconds, the owner PID and native thread ID, encoder generation/PID and the capture session. Pipe failures also record expected/observed descriptor identity and access flags, errno, exit status and a bounded stderr tail in cloudlog and the sidecar. These records help correlate a short offroad close/dup trace with the correct process, thread and descriptor generation. Cleanup attempts bounded termination and child reaping even if pipe close fails. For invalid/broken pipes only, the recorder waits 0.5 seconds and retries at most twice per recording activation after the previous worker has finished and its child has been reaped. Failed sidecars and partial videos remain intact; recovered files start a new timestamped capture session in the same route folder. A gap is not filled with invented frames. `REC...` indicates startup/recovery; `REC!` indicates a latched failure. Storage errors, repeated queue drops, capture overruns, exhausted retries or an unreaped encoder stop recording until an explicit retry. FD identity checks help diagnose external closes/reuse but cannot eliminate a race with an uncooperative native close. The selected mode remains stored. Actual C3 ffmpeg/libx264 support, UI load and simultaneous FlexRay capture must be checked on the device. This feature does not change standard lead outputs or vehicle control. The existing `RECORD=1` development/Clip path keeps its original behavior and disables the menu controls for that run.

Bench validation should confirm FTDI discovery, the configured clock, received frames, and the resulting rlog. Check joint USB operation separately when using both an FTDI logger and an external Panda.

`git submodule update --init --recursive` checks out the exact submodule commits recorded by this branch.
Do not use `git submodule update --remote` to prepare a matching device checkout.
When integrating an upstream release, merge and publish the forked `panda` and `opendbc_repo`
commits first, then record their new pointers here. The commits must be reachable from the URLs in `.gitmodules`.
This branch integrates upstream master directly; it does not merge the release stabilization history first.
Source packages now live under `openpilot/`; use the repository root for SCons and dependency setup.
The base WIP defaults to AGNOS 20.8-sunnypilot.1. This test branch selects StarPilot C3 AGNOS through its deployment version and C3 manifest; the current target is 20.8.3. Vehicle validation remains separate.

Land Rover uses safety model **39** because upstream uses **35 for BYD**, **36 for Volvo**,
**37 for BMW**, and **38 for MG**. Upgrade the application and Panda firmware together.
Regenerate CarParams using the normal startup/fingerprinting process; do not reuse legacy Land Rover safety ID 35.
Pandad rejects a legacy Land Rover configuration that would otherwise select BYD safety.

The pinned `opendbc_repo` retains the Defender WIP implementation and adds Range Rover Vogue 2017. Select **Land Rover Range Rover Vogue 2017** in Vehicle settings if automatic detection is unavailable. The Range Rover uses stock ACC and the standard MADS/UEM and brake settings described below. With MADS enabled, CANCEL after confirmed ACC Off disengages steering; selecting GAP 4 alone is not a steering-disengagement input. Vehicle validation remains pending.
RR2017 `CR00.VSetDist` uses the legacy 14-bit, 0.01 km/h decode. The decoded target stays in `stockCruiseSetSpeedKph` and `cruiseState.speed`; `cruiseState.speedCluster` separately reproduces the legacy integer rounding and fixed +5 km/h display correction (the old UI used `+5.5` with an integer cast). The common MAX display converts that corrected km/h value once for mph. Missing, expired, zero or inactive values do not acquire an offset. This restores a known display behavior; exact agreement with the stock cluster still requires vehicle confirmation.
The release integration branches are retained locally for comparison and rollback;
they are not published clone targets on GitHub.

<br><br><br><br>


![](https://user-images.githubusercontent.com/47793918/233812617-beab2e71-57b9-479e-8bff-c3931347ca40.png)

## 🌞 What is sunnypilot?
[sunnypilot](https://github.com/sunnyhaibin/sunnypilot) is a fork of comma.ai's openpilot, an open source driver assistance system. sunnypilot offers the user a unique driving experience for over 300+ supported car makes and models with modified behaviors of driving assist engagements. sunnypilot complies with comma.ai's safety rules as accurately as possible.

## 💭 Join our Community Forum
Join the official sunnypilot community forum to stay up to date with all the latest features and be a part of shaping the future of sunnypilot!
* https://community.sunnypilot.ai/

## Documentation
https://docs.sunnypilot.ai/ is your one stop shop for everything from features to installation to FAQ about the sunnypilot

## 🚘 Running on a dedicated device in a car
First, check out this list of items you'll need to [get started](https://community.sunnypilot.ai/t/getting-started-using-sunnypilot-in-your-supported-car/251).

## Installation
Use [First install on comma three](#first-install-on-comma-three) or [Update an existing C3 checkout](#update-an-existing-c3-checkout) for this WIP. For general sunnypilot setup, see [installation instructions](https://community.sunnypilot.ai/t/read-before-installing-sunnypilot/254), as well as a complete list of [Recommended Branch Installations](https://community.sunnypilot.ai/t/recommended-branch-installations/235).

## 🎆 Pull Requests
We welcome both pull requests and issues on GitHub. Bug fixes are encouraged.

Pull requests should be against the most current `master` branch.

## 📊 User Data

By default, sunnypilot uploads the driving data to comma servers. You can also access your data through [comma connect](https://connect.comma.ai/).

sunnypilot is open source software. The user is free to disable data collection if they wish to do so.

sunnypilot logs the road-facing camera, CAN, GPS, IMU, magnetometer, thermal sensors, crashes, and operating system logs.
The driver-facing camera and microphone are only logged if you explicitly opt-in in settings.

By using this software, you understand that use of this software or its related services will generate certain types of user data, which may be logged and stored at the sole discretion of comma. By accepting this agreement, you grant an irrevocable, perpetual, worldwide right to comma for the use of this data.

## Licensing

sunnypilot is released under the [MIT License](LICENSE). This repository includes original work as well as significant portions of code derived from [openpilot by comma.ai](https://github.com/commaai/openpilot), which is also released under the MIT license with additional disclaimers.

The original openpilot license notice, including comma.ai’s indemnification and alpha software disclaimer, is reproduced below as required:

> openpilot is released under the MIT license. Some parts of the software are released under other licenses as specified.
>
> Any user of this software shall indemnify and hold harmless Comma.ai, Inc. and its directors, officers, employees, agents, stockholders, affiliates, subcontractors and customers from and against all allegations, claims, actions, suits, demands, damages, liabilities, obligations, losses, settlements, judgments, costs and expenses (including without limitation attorneys’ fees and costs) which arise out of, relate to or result from any use of this software by user.
>
> **THIS IS ALPHA QUALITY SOFTWARE FOR RESEARCH PURPOSES ONLY. THIS IS NOT A PRODUCT.
> YOU ARE RESPONSIBLE FOR COMPLYING WITH LOCAL LAWS AND REGULATIONS.
> NO WARRANTY EXPRESSED OR IMPLIED.**

For full license terms, please see the [`LICENSE`](LICENSE) file.

## 💰 Support sunnypilot
If you find any of the features useful, consider becoming a [sponsor on GitHub](https://github.com/sponsors/sunnyhaibin) to support future feature development and improvements.


By becoming a sponsor, you will gain access to exclusive content, early access to new features, and the opportunity to directly influence the project's development.


<h3>GitHub Sponsor</h3>

<a href="https://github.com/sponsors/sunnyhaibin">
  <img src="https://user-images.githubusercontent.com/47793918/244135584-9800acbd-69fd-4b2b-bec9-e5fa2d85c817.png" alt="Become a Sponsor" width="300" style="max-width: 100%; height: auto;">
</a>
<br>

<h3>PayPal</h3>

<a href="https://paypal.me/sunnyhaibin0850" target="_blank">
<img src="https://www.paypalobjects.com/en_US/i/btn/btn_donateCC_LG.gif" alt="PayPal this" title="PayPal - The safer, easier way to pay online!" border="0" />
</a>
<br></br>

Your continuous love and support are greatly appreciated! Enjoy 🥰

<span>-</span> Jason, Founder of sunnypilot

### Land Rover settings (C3 TICI FlexRay WIP)

Open **Settings → Vehicle** for lane position preference, Defender radar markers, FlexRay recording and screen recording. Existing values and driving-state restrictions are preserved. Vehicle selection remains in **Vehicle**; Blendful and model selection remain in **Models**. The C3 Land Rover list uses one setting per row without separate category-title rows. Lane position and screen-recording mode keep their controls on the same row; details expand when the row title is tapped. Lane-position unavailability is shown only while applicable. The **Gear display** setting retains the existing selector and unconfirmed gear-candidate data. The driving-screen lane-position shortcut is unchanged. The C3 FPGA page shows USB connection and the manual JTAG workflow; it requires the matching hash-pinned bundle and configured tool profile before programming is enabled.

Enable **Settings → Vehicle → Gear display** to compare the CAN0 `0x18D` raw gear candidate with the `0x108` selector display on a C3 Defender. The option defaults to off, persists across restarts and applies immediately. A bold, size-72 single-line readout appears on the left above the FlexRay status and driver-icon area: **D / 7**, **SA / 7**, or **S5 / 4**. The left value is the selector display (sport automatic is `SA`, manual sport selections are `S1`–`S8`); the right value remains the unconfirmed raw gear candidate. These values may differ. The candidate is not a confirmed mechanically engaged gear and is not clamped to 1–8. Either value is replaced by `--` when missing or older than 0.5 seconds. The layout reserves bottom debug/alert space; the fixed radar readout sits above the gear. Explanatory lines are omitted. The display works independently of radar markers and LKAS engagement, yields to major alerts and the lane-position editor, and never changes steering, cruise control or driving-gear validation. Original CAN data remains in the normal driving logs. If a screen recording is needed with radar markers off, select **UI Screen Recording → On** separately.

The general CAN DBC defines `GEAR_CODE_CANDIDATE_RAW`; the separate radar DBC adds raw Q/R/F views for all 40 slots. Their physical roles remain unconfirmed. In particular, F=0 does not by itself remove a radar candidate or identify an empty slot.

## RR2017 standard MADS/UEM

RR2017 uses the normal Steering MADS, UEM and brake settings; the Land Rover
specific MADS switch is removed. UEM On requires a fresh actual ACC Off→On.
UEM Off cannot enable steering on this vehicle, which has no separate LKAS
button. Cruise standby or a held SET/RES does not substitute for ACC activation.
All three brake choices are pinned with the Panda profile at startup; changes
saved onroad take effect after restart. Startup/recovery directly into ACC On
cannot rearm steering. CANCEL after confirmed ACC Off still disables lateral.
An explicitly disabled legacy RR2017 switch migrates once to global MADS Off;
saved UEM and brake choices are preserved. Torque tuning and stock longitudinal
control are unchanged.

## Defender MADS engagement

LKAS requests wait for a matching Panda health sample received after the request,
up to 250 ms, including when ACC is off. Cached permission cannot activate a new
request. The exact green B0/mode 6 driver-override report and normal green
30/mode 3 report belong to the same active ACC session. With UEM On, a valid
inactive-to-active transition into either report can request steering once;
returning from override does not create another request. The gray 50/mode 6,
gray D0/mode 6, and observed ASL-related 00/mode 0 or mode 6 reports can only
retain an already authorized lateral session. Their ACC meaning remains
unconfirmed and they cannot request a new session. Other flag/mode
combinations remain unconfirmed. Startup or input recovery already in an active
state cannot create an automatic request. CRC, freshness, brake mode, explicit
button disengagement and steering-speed limits remain enforced.
The warning bridge checks source times after polling its alert input. For a
continuous low-speed warning, a matching Panda TX echo can also identify an
already-notified one-shot when the same warning is selected again. This is
separate from a live audio receipt and is not speaker/ECU acknowledgement.
Invalid input, expiry, option Off or a different urgent alert restores device
audio. First device-audio onset before the echo is not guaranteed suppressed.
The soundd subscriber uses its actual 20 Hz consumer rate for message checks;
this does not remove source-validity, freshness, or receipt requirements.

The host and the pinned opendbc safety implementation must be updated together;
Panda firmware must be rebuilt with that safety header.

Use the standard **Settings → Steering → Customize MADS** options. The separate
**Independent LKAS** selector has been removed. Existing installations with that
old selector enabled migrate once to **UEM Off**; subsequent UEM selections are
left unchanged.

- **UEM On:** a valid stock ACC Off→On transition also enables steering. The OEM
  LKAS bit need not already be On. Either transition of that latched bit represents
  one LKAS button action and toggles steering, including while ACC remains active.
- **UEM Off:** ACC activation does not enable steering; use the LKAS button.
- **Remain Active:** braking cancels stock ACC while steering remains enabled.
  A fresh LKAS button action can also enable MADS while stopped with the brake
  held. Actual steering output still requires the normal minimum steering speed;
  neither brake release nor an ACC edge while braking creates this button request.
- **Pause:** steering pauses while braking and resumes after brake release if
  the same valid session remains. A button action or input fault cancels it.
- **Disengage:** braking disables steering. Brake release alone cannot restart it;
  a new actual ACC activation with UEM On, or a new LKAS button action, is required.

The first observed LKAS value and already-active ACC at startup or after input
loss are not new driver requests. CRC, counter, input freshness, Panda permission,
explicit manual disengagement and steering limits remain enforced. Unknown ACC
semantics cancel the current steering session; recovery directly into On is not
an enable request. A new valid driver action is required.

Below the Defender's 50 km/h steering threshold, MADS can stay enabled with the
low-speed warning. The gateway HUD request carries **standby enabled / steering
inactive**, while the steering request stays neutral. Output begins only above
the unchanged threshold when all other checks pass. Actual cluster appearance
still depends on the gateway and vehicle and needs device confirmation.

On C3, the MADS customization page can be opened onroad to save brake preferences.
Changes take effect after restarting sunnypilot, together with the Panda profile;
they do not switch safety settings during driving. UEM and the main MADS toggle
are changed offroad. The matching host, opendbc safety rules and Panda firmware
are required. These options do not enable longitudinal control or change FPGA
CAN/SPI formats. Physical vehicle validation remains pending.

## Land Rover settings layout

On this C3 FlexRay WIP, Land Rover settings are integrated into
**Settings → Vehicle**, below the existing vehicle selector. There is no separate
Land Rover sidebar page. They appear for a manually selected Land Rover or an
automatically identified Land Rover, including its saved identification history
while offroad. Selecting a different brand takes precedence over that history.
Only features supported by the selected vehicle and this branch are shown.
Model selection and standard sunnypilot settings stay in place.

- Set MADS under **Settings → Steering**; set UEM and brake behavior under
  **Settings → Steering → Customize MADS**. Vehicle does not add or edit those
  shared controls. Engagement defaults and safety behavior remain unchanged.
- Lane position: the existing preference editor and supported Blendful/model
  conditions, including the onroad touch entry and automatic return behavior.
- Radar/gear display and live screen recording appear only in the C3 TICI
  FlexRay WIP where those features are integrated.
- The three FlexRay recording options and receive indicator are visible only
  for the supported Defender in this FlexRay branch. Other vehicles hide them
  without changing saved options or the capture process.
- FPGA maintenance appears inline in **Settings → Vehicle** for the selected
  Defender on this C3 WIP. The firmware notice opens that same update card.
  Opening Vehicle settings does not change saved options or start programming. Start/retry searches for USB again
  and requires one confirmation before the guarded update. Page changes do not
  stop a running job; reopening shows its status. The requested update/result
  screen does not return home on inactivity. Leaving it restores the previous
  screen timeout. Connection instructions stay visible without a Help button.
  The progress bar contains the current stage/percentage and required action.
  A saved success is only a previous-operation record: a newly opened card or
  changed USB connection shows **Previous record; current board unconfirmed**.
  A fresh CAN report can separately show **Received firmware matches the file**,
  without certifying the current USB board's flash job. A current verified write is reported as **Written and verified**
  after local work finishes; running firmware is confirmed separately. No JTAG action runs merely from opening
  the menu. The CAN identity has no USB serial and is not an attestation of an
  arbitrary connected board. Full diagnostics remain in the local update logs.

Existing saved values are retained, except for retiring the legacy automatic screen-recording mode described above. The lane editor is shared with the driving
screen; moving the menu does not change lane offsets, steering or logging formats.

### Defender marker JSON journal (C3 TICI FlexRay WIP only)

When Defender lead markers are enabled onroad, marker evidence is written even
with screen recording **Off**. This does not capture screen pixels, run an encoder,
publish vehicle CAN, modify radar values, or change control/safety conditions.
The optional marker-video postprocessor remains an unfinished, paused PC tool.

Files are local under `/data/media/0/ui_marker_logs/<route>/`, named
`markers-<session>-0000.jsonl.gz`. Read them with `gzip.open(path, "rt")` and
`json.loads(line)`. Each file starts with a versioned header, followed by sampled
records and an end record. A `.partial.jsonl.gz` file is active or interrupted;
`journal-status.json` records completion/error and cumulative losses. No original
CAN payloads are duplicated. Use the header's DBC name/hash and bus, publication
counter/times, slot and member2/member3 receipt times to find the original rlog data.

- Sampling is 5 Hz, with major selection/display transitions capped at 10 Hz.
  It is not an every-frame record. Render history gaps, coalescing, queue drops,
  byte-limit omissions and write failures are explicit.
- `render.latest.items` records actual drawing-call outcomes: targets, text,
  units, anchors/bounds, label and connector positions/reasons. `context` contains
  colors, viewport and available camera buffer ID/times; unavailable values are
  JSON `null`. Drawing-call timestamps do not acknowledge final display presentation.
- `selection` is computed candidate/decision evidence. Its audit/decision ages
  and match flags distinguish sampled or retained computations from current drawing.
  Receiver observations are separate from a cached drawing's original publications.
- `source_lifecycles` and receiver lifecycle rows record observed initialization,
  empty/reuse/classification/continuity boundaries and the raw 8-bit publication
  counter. A host generation is scoped to the render instance and slot; it is not
  a permanent physical vehicle identity or a confirmed stock ACC target.
- Model/radar distance values and their original times are retained separately.
  Distance differences are not automatically corrected. The source header contains
  checkout commits and actual runtime file/DBC hashes; a HEAD hash alone does not
  prove that the worktree was clean.

The UI hands off bounded immutable data. A dedicated worker serializes, compresses
and stores it through an eight-entry queue. Files rotate at 60 seconds or 8 MiB of
uncompressed samples. The journal has its own ownership/lock and retention policy,
separate from UI videos: at 1 GiB total or less than 1 GiB free, only older completed
owned journal route folders are removed. Active, partial and unknown folders are
protected. If space cannot be recovered or writing fails, the journal stops and
reports the reason through cloudlog; rendering, native capture and control continue.
A normally closed file can still contain sampled gaps: inspect its counters.
The private journal bridge uses worker-confirmed sampling before pickling.
Missing or delayed acknowledgements leave sampling to the writer. Only history
already acknowledged by the same render instance is pruned; latest projection
audits and unacknowledged transitions remain available. `journal_bridge_revision`
2 counters distinguish ordinary sample coalescing from queue drops and errors.
`bridge_coalesced_draws` is a subset of `coalesced_draws`, not an additional loss.
The existing 5 Hz samples, major-transition cap, queue and file bounds remain.

With Defender markers enabled, optional `ui_render_costs` revision 2 separates
camera, model overlay, fade, HUD, developer UI, torque bar and other overlays.
Counters contain thread CPU and wall time; nested phases overlap. They exclude
application frame begin/end, UIState processing and final screen presentation.
Marker geometry and layout retain their existing UI caches and current-input
checks. A separate preparation process was tested locally and was not adopted:
input preparation and IPC exceeded the measured UI savings. Actual C3 CPU
improvement still requires device measurements.

The worker converts finite NumPy numeric scalars to native JSON numbers; non-finite
numbers remain unknown (`null`). Unsupported or over-deep record values produce
an explicit omission with phase/field and cumulative serialization counters. Later
valid samples continue. `journal-status.json` retains `last_record_error`; actual
file/space failures still stop only the journal. No screenshot or encoding is
started for this conversion.

After manually disabling Defender MADS, stock ACC can continue without repeatedly
showing the minimum-steering-speed advisory. Enabled MADS below the threshold keeps
the advisory and the existing steering-speed restriction. Other alerts remain.


### Blendful with compatible stock and custom runners

This C3 Flex WIP connects the existing sunnypilot Blendful controller to the default Scarab stock runner as well as compatible modeld_v2 runners. It keeps the selected model weights, inference engine, acceleration and stop logic. Both paths apply a single correction at their existing action boundary before lateral smoothing. The existing lane confidence, geometry, speed, driver intervention and lane-change guards remain in effect. Stale, incompatible or non-finite inputs receive no correction.

Configuration support uses `openpilot/sunnypilot/models/blendful_support.json`, a specification review registry joined to the existing model catalog and loader identity. It records model name, catalog version/ref, source, runner, status and reason; common output specifications are stored once. The reviewed 33-point/20 Hz parser contract covers path, lane position/probability/uncertainty, coordinates and units. Registered compatible stock and custom models can enable Blendful and lane preference while offroad, without a previous onroad run or a separate inference test for each artifact. UI and sunnylink use the same lookup and do not read model files or run inference for settings.

New model versions, changed catalog/artifact identities and unreviewed runners show **review pending**. Missing required outputs or incompatible specifications show **unsupported**. Saved settings are retained. The initial review covers 83 qcom and 30 chestnut catalog entries plus the two stock defaults, sharing five parser contracts. Review used metadata only; catalog artifact hashes identify versions and do not imply full weight-file verification. To list the reviewed entries, run `python3 -m openpilot.sunnypilot.models.blendful_support --reviewed`; without that option, the list is derived from the device's existing cached catalog. The offline metadata inspector is separate from the runtime settings lookup.

The existing `BlendfulModelSupport` cache records runtime output diagnostics and no longer grants settings permission. Actual correction still checks the loaded runner contract and each live frame's values, freshness, calibration, speed, steering activity and driver intervention. Unsupported layouts are reported in modeld's cloudlog, with `modelDataV2SP.blendfulReason=inputInvalid` for rejected inputs. No alternate model or runner is selected because of a failed check. A compatible specification permits configuration; it does not certify successful model execution or road performance.

`modelDataV2SP` retains the original pre-correction curvature, pre-smoothing correction and guard diagnostics. Final actions remain in `modelV2` and `drivingModelData`. A parser contract or offline test is not a vehicle-performance validation. Scarab artifact metadata and a CPU forward pass with synthetic inputs have been checked; on-device timing and road behavior with this change still require separate testing.

### sunnylink configuration

After the owner registers the device with their own sunnylink account, the existing Models and Land Rover settings can expose this branch's Blendful/lane preference, FlexRay recording/status, radar/gear display and explicit screen-recording choices. Vehicle, branch and device capabilities control availability. Lane preference uses the same integer levels (-10 left, 0 center, +10 right), not centimeters, and the device rechecks live edit guards. Existing settings and legacy preference fallback are preserved.

The device validates these added settings again when `saveParams` writes them, including their ranges, parent toggles, actual-model compatibility and current onroad/offroad conditions. Missing or stale device state rejects the change. Generated `settings_ui.json` comes from `settings_ui_src/pages/` YAML; edit the YAML and run the compiler. FPGA programming, USB selection, retry and reboot remain device-menu operations; this change adds no remote firmware action or web-page modification. Account registration and live sunnylink verification are performed separately by the owner.

### Read-only radar marker validity

Marker scan assembly uses relevant CAN Event timestamps. Host idle time only
expires displayed observations, so delayed processing cannot prematurely destroy
an in-progress scan. Assembly still checks the existing sequence, member, length
and CRC contract; display freshness keeps its existing limit and also checks each
M2/M3 receipt. Motion polling runs independently of bounded CAN processing.

The display has no host minimum/maximum range or speed-based distance horizon.
Occupied finite observations, vacancy, member age, reinitialization and observed
slot continuity remain distinct. Geometry still requires a valid calibration and
observed ground support at the target position. A valid radar projection below
the viewport can use a bottom-edge proxy: its slot label gains `*` and a connector
points toward the lower visible boundary when unblocked. The original projected
point and the drawn proxy are recorded separately; this is not a vehicle-position
or range correction. Invalid calibration, left/right/top outside points, unavailable
placement and warning-priority suppression remain hidden. Road-path drawing limits are independent of marker projection.

Radar labels show the slot number without a `?` prefix or suffix. Ambiguous or
unconfirmed observations retain their existing colors and sampled JSON selection
state; a plain slot label is not a confirmed vehicle or OEM ACC target. Ambiguous
candidates can still be displayed as two hypotheses, while supported general
slots remain independent. No model lead-distance matching selects radar
candidates; radarTracks, radarState.leadOne and vehicle control remain unchanged.
The known 03D slot-15 distance-jump and 6.9 m counterexample remains unresolved.

Existing range/lateral stability limits also mark an observed history boundary
when a jump has no explicit initialization pattern. This boundary survives
coalesced display snapshots; a recovered slot cannot silently reuse an older
stationary reference. It is not a physical vehicle identifier. The JSON receiver
timing record includes bounded per-slot continuity reasons, original member
times, measured deltas and a separate signed speed prediction. These diagnostics
belong to the last accepted publication, which may differ from cached draw
inputs. They neither add a validity gate nor retrospectively reject an earlier
observation because of a later jump. Radar analysis uses the user-selected fixed distance offset described below.

Turn indicators, including both indicators together, are recorded as display
metadata and do not by themselves suppress radar candidates. Motion revision 11
continues to use the measured speed and IMU motion with the same uncertainty,
slot continuity, freshness and projection guards. Trial selection and emphasis remain separate from general slots and the processed green lead.
This is a read-only marker policy and does not change MADS, LKAS or Panda rules.
Restart the UI after updating: private observer IPC version 9 rejects mixed
parent/child policy versions until both are running the updated code.

Marker JSON retains sampled candidate ranks, member and processing times,
uncertainty, projection/layout exclusions and actual draw-call records. JSON
recording remains independent of optional screen recording, with the same 5 Hz
sampling, bounded queue and background writer. Recorded draw calls do not prove
final screen presentation or physical lead accuracy.

### Current ground, stationary reacquisition and fixed marker values

Display-only ground projection preserves the normal motion-path calculation.
When that path folds or is too short, it can use a uniquely observed monotonic
segment, or current enclosing lane/road-edge heights that agree in range, grade,
height and lateral uncertainty. This conditional surface is a display trial,
not a confirmed road or independent sensor measurement. It never extends a short
path straight or changes candidate selection. Calibration/model freshness and
screen/alert guards remain active.

Stationary reacquisition can also start after two distinct fresh forward-creep
motion observations followed by a quiet stop. Curvature uncertainty, the travel
budget and continuous pose checks remain; an old consumed moving sample or
already-stopped startup cannot create a new reference. New accepted observations
must still pass CRC, sequence, lifetime, pending-conflict and generation checks.
Normal eligible-observation evidence is tracked separately from rank membership,
so entering the displayed pair need not repeat already valid normal scan history.
Motion polls never count as new scans or promote another lead.

The numeric panel has two fixed rows: green model distance and relative speed
above cyan radar candidate distance and relative speed. The radar analysis
uses **raw distance minus 4.08 m**, exactly once, for candidate geometry,
marker projection and distance readout. Raw radar observations and relative speed stay unchanged. Nonpositive
corrected ranges remain in the audit but are not forward candidates or markers.
The fixed offset was selected by the user from the earlier one-point experiment;
it is not independently verified physical calibration or a full sensor transform.

There is no separate yellow corrected-distance cell or slot prefix in the
numeric panel. Model and radar distances start at the same left edge. Relative
speed uses a fixed numeric column with a 12-pixel gap (at full scale), without
reserving space for a slot label. Missing values use `-` without moving the
speed column. Backgrounds cover only the actual strings. JSON
records the raw Target, corrected distance, policy and receive/generation keys;
the retired distance-comparison toggle is absent from Vehicle and sunnylink.
Existing local values and legacy comparison records are preserved. Model distance
and vehicle control are unchanged. Projection/calibration,
expiry, pending conflicts and warning priority continue to gate draw calls.
CPU average/MAX uses size-52 text above REL DIST in right-debug mode. The first
number is the mean across reported cores and the second is the busiest core in
the same latest deviceState sample (normally about 0.5 seconds). These are not
one-minute averages or historical peaks. Existing samples and text caches are
reused without adding a polling or logging process.



### PC UI startup checks

Use the branch's prepared Python environment and dependencies. The PC-only C3-size
startup fixture makes the desktop scale explicit and observes actual UI render
messages for four seconds:

```bash
xvfb-run -a python -m openpilot.selfdrive.ui.tests.pc_ui_smoke
```

Missing LFS images fail with their path and preparation instructions. Use the
repository's `lfs.py pull` in an isolated test copy, or add
`--asset-source /path/to/existing/clone` to resolve only size/SHA256-matching real
assets from that clone. The fixture never downloads assets, changes tracked
files, or substitutes placeholder images. It is a PC offroad startup/render
check; comma-device camera/onroad validation remains separate. Native desktop
window faults must still be investigated if they recur.

Marker JSON additionally records bounded ground-support subreasons, accepted
observation qualification/reset reasons and a comparison of at most two observed
moving/creep seeds. These are diagnostic fields, not new candidate permission,
physical target identities or changes to raw radar values. Existing worker,
sampling, expiry and source-generation rules remain in force.

CCM H+/H- and vertical comparison calculations and their menu have been removed.
Raw CAN/DBC data and older recorded JSON remain available for analysis; the
shared raw-minus-4.08 m radar analysis range remains active. Restart all services
after rebuilding so the UI and observer use the same implementation.

### Defender stock ACC observation (C3 FlexRay WIP)

With FlexRay logging enabled on an identified Defender, the optional read-only observer
combines CAN1 cruise HUD, CAN0 wheel/pedal observations and native FlexRay switch
history. Existing Developer UI enables its two-line onroad display; other warnings
and the lane preference editor take precedence. Stop history retains observed RES
or pedal input until movement, and distinguishes incomplete input history from
no observed input. A recorded RES history is not a current launch request.

The existing `flexrayStatus.stockAccObservation` rlog field records per-input receipt
times, validity, raw observations, stop intervals and classification times at up to
10 Hz. It uses the existing status publisher; there is no extra video capture or
raw CAN file. With capture disabled, missing native inputs, or an old schema,
observations remain unavailable or partial. These diagnostic classifications do
not authorize launch, brake hold, MADS, or vehicle control.

### Offline warning validation fixtures

The C3 FlexRay WIP includes a PC-only envelope-copy tool for reviewing the
M70/M94/M95/M96/M97/M120 warning hypotheses. These mode names are not FPGA
opcodes. Only the existing M70 warning test is supported by build6; the copy
tool does not enable other tests on a device or send packets.

```bash
python -m openpilot.selfdrive.car.landrover.warning_bench_cli --list
python -m openpilot.selfdrive.car.landrover.warning_bench_cli --template hands_end_with_m94 > /tmp/warning-plan.json
python -m openpilot.selfdrive.car.landrover.warning_bench_cli --input /tmp/warning-plan.json --output /tmp/warning-copies.jsonl --simulate
```

Without `--simulate`, frames remain unchanged. Templates are synthetic; they
contain no original driving data. Outputs retain original/derived envelopes,
mode, phase, source epoch, receive/evaluation times and input identifiers.
A complete result ends with `offline_fixture_end`; a file without this footer
is incomplete. This footer establishes file completeness, not trial success or
physical output. Unchecked CRC fields are null, including default passthrough. Existing output and input files are never overwritten.

With fixture simulation active, the tool validates CRCs, preserves unrelated
bytes, and stops changes on a
received warning among the six selected fields, invalid/stale input, reset,
cancel or the fixed three-second deadline. Other warning encodings remain
unknown. No UI worker, vehicle control, Panda permission, firmware image or
live transport is added. Separate cluster-bench validation and explicit device
execution are required before any additional physical test mode is used.

Complete-copy validation does not establish cut-through FPGA timing. The C2
inner checksum precedes its protected data; the PC tests include equal-prefix
inputs that require different early output checksums. No buffering, CDC,
command layout or additional live firmware mode is implemented by this tool.

### C3 build15 warning runtime and device trials

Build6 remains the default/restoration image. The additional explicit choice is
**Build15 (warning trial)** in Vehicle -> Land Rover -> FPGA.
Build13/14 packages and choices are retired. Saved retired selections resolve
read-only to build6; retired queued jobs are rejected. No selection starts an update.
Build15 BIN:1,539,752 bytes, SHA-256
`e76090ba3b27973436067b4eb32382c7d856a3b92608f1d5bda0e4d0e41e153a`,
source `dc027bd8b1aa234c64ee3efc258f5523e95d48b0` (FPGA owner's local-only source).
SPIx4/address0 requires exclusive erase end **0x180000**, unlike build6's0x170000.
The bundled resident-bridge license and provenance accompany the image.
Existing build13/14 wire reception remains compatible; removing packages does
not erase Git history or reprogram an installed board.

Exact live2.0.0/build15 supports the two C1 icon probes. Stop in P, disengage
steering and cruise and release pedals. Select one item and Start test;
Cancel/menu close, stale input, warning priority or2s withdraws it.
C1 requests no additional chime; cluster response requires observation.

The separate ADAS hold trial requires D, active stock ACC, all four wheels
stopped, no pedal input and inactive openpilot longitudinal control.
Existing LKAS/MADS engagement and Panda lateral permission may remain active;
this trial does not change steering authorization or steering limits.
There is no ADAS menu or Prepare button.
Once those conditions are current, release and press the physical ADAS button
after the neutral interval. Eligibility alone or an already-held button sends
no request. One event token is held through the existing single25Hz
HUD sender. Movement, pedal input, ACC disengagement, warning priority,
missing input or loss of the required current state ends the request.
Recovery requires another fresh release/press; an old menu request cannot start
or cancel this physical-button lifecycle.
After a normally issued low-speed warning pulse has expired, its unchanged
`belowSteerSpeed/warning` notice alone does not block a new physical ADAS press.
Other warning/disable events and invalid or stale inputs still cancel the trial.
A warning suppressed at startup or source recovery is not a completed pulse.
Bounded host diagnostics distinguish the final block reason from input eligibility
and retain validated button-edge counts/times and the accepted edge time.
These are host observations, not vehicle acceptance or proof of movement.
This tests an M63 context hypothesis, not a proven launch permission or RES
button transmitter. Opening or closing the warning-test menu does not arm it.

For supported Defender warnings with vehicle replacement enabled, the selected
`selfdriveState.alertSound` is set to `none` before publication under a current
vehicle-routing lease. The alert type, text, priority, visual warning, events and
vehicle HUD request remain unchanged. Normal HUD transport readiness is checked
in advance; a new warning does not wait for its own TX echo to suppress comma's
first tone. Routing is separate from transport receipts and is not a speaker ACK.
There is no additional soundd callback mute. Unsupported/unmapped warnings,
OFF, real routing expiry or output failure use comma audio. A failover keeps
comma ownership until that event clears, avoiding mid-tone ownership switching.
Old display-only alert retention does not restart a delegated one-shot.

The reviewed low-speed/driver-monitoring warning mapping remains. C1/sound
requests use2s bounds; fresh LEVEL display and same-token ADAS hold have their
own lease policies. Logical pulse windows do not prove physical beep counts.
Panda fault history (including CAN IRQ and outputReadback) is retained for
diagnosis and does not itself block optional warning/ADAS trials. Current receive
validity, freshness, matching Panda configuration and per-trial vehicle conditions remain.
Host/Panda/FPGA must match and all device services must restart after updating.
Real cluster/audio/ECU effects and cold-boot stale-queue exclusion remain
unverified. Device programming is a separate explicit action.

### Historical independent-counter logging trials

Build10 is historical and is no longer a bundled or selectable image.
Its source `ea053a8b2e47228e9f7d32352c81fc75b8c11ea6` and previous results
remain analysis evidence. The following describes the counter prediction limitation,
not an additional firmware choice.

C2 learns its own cycle+8/counter+2 relationship from two qualified originals
and checks every later qualified completion. It predicts the next counter,
retains the prior protected body and prepares CRC8 before the frame. A mismatch
or loss of confidence selects subsequent original forwarding and relearning;
learning does not extend the existing lease or absolute test deadline. There is
no whole-DADC4us delay. Existing steering/HUD and source4/5/6 logging are retained.

This is prediction, not same-frame counter copying. A sudden counter-phase
change with normal header spacing can produce one incorrect predicted frame
before completion reveals the mismatch. New-counter/old-body ECU acceptance,
physical timing and cluster/chime effects remain unverified. Regenerating
internal CRC8 can hide errors in the replaced region or later cache storage
faults; outer CRC24 syndrome preservation is a separate property.

The historical build10 image contained the historical twelve tests. The host no longer
starts them. Historical PC fixtures retain explicit mode/identity, request age,
cancellation and the3s absolute limit for regression.
Retired build7/build9 cannot start a test. Their identities are still observed:
known no-log build7 holds native capture, and fresh logging-capable build5/6/9/10/11
can release that pause without changing the user's recording settings.
Unknown or stale identity cannot release the pause. Missing raw data is not
replaced by fabricated packets/statistics.

Source5 is the current selected original input. Source6 can contain a predicted
current counter with the prior C2 body. Do not treat every byte mismatch as
USB corruption or loss. Pairing needs existing source/cycle/receive times and
queue-drop evidence; no unique FPGA frame identifier/cache-age timestamp or
new prediction-confidence ACK is added. Firmware identity is a manual release
number, not source/bitstream attestation.

The shared radar analysis range subtracts **4.08m**, exactly once, for selection,
projection and readout. Raw radar observations and model leadOne stay unchanged.
This user-selected analysis offset is not a universal vehicle calibration.


### C3 build15 single-byte trials

Vehicle -> Land Rover -> Vehicle warning test adds **Automatic one-byte value trial**.
Select `mod byte first last step`, for example `1 0 0x00 0xFF 1` (payload byte0..25).
Each permitted MASKED_SET request lasts2seconds followed by1second OEM pass-through;
CRC/counter targets and forbidden warning clears are excluded, with the mask shown.
The run requires fresh exact build14 or build15 identity, P, four stopped wheels, both pedals
released and disengaged steering/cruise. Cancel, screen close, an alert or input loss
stops the whole sweep; recovery never resumes it automatically. The settings page
keeps its owned interaction timer refreshed, while explicit navigation still works.
Requests, tokens, phase timestamps and provenance are recorded through existing
sendcan/cloudlog paths; they do not acknowledge the ECU's visible or audible result.
Select **Build 15 (warning trial)** to prepare this image manually while offroad.
Build6 remains the default/restoration choice. Existing build14 reception is retained.
Build15 additionally provides A/B warning patterns and a resident JTAG-SPI bridge.
Image verification and package selection are implemented; resident-first-probe
selection based on a fresh running identity still requires host integration.
A target filename alone must never select resident mode or trigger an automatic
helper fallback. PC checks do not prove board programming, ECU acceptance,
physical sound output or a verified running build15.



### C3 relay readback diagnostics

The DOS relay readback check remains active. A bounded MCU RAM record distinguishes
the first two-tick mismatch from the latest pin state and a later normal comparison;
the fault bit itself is not cleared. The existing Offroad, confirmed ignition-off
USB diagnostic reader retrieves this record once per idle transition, at no more
than one optional transfer per second. No extra onroad USB query is made. A short
response or USB failure suspends optional queries until a new connection. Existing
health/CAN packet formats and normal USB failure handling remain unchanged.

Look for `Panda relay readback` in the regular logs. `first_valid`, `evaluated`,
`current_mismatch`, `recoveries` and the packed PC10/PC11 pin states distinguish
history from the last observed comparison. An `offroad_cache` report retains its
original observation time. It is not a live pin measurement or a relay-function
confirmation. A fixed `rxBufferOverflow` counter is prior MCU CAN queue history,
not a new `LIBUSB_ERROR_OVERFLOW`; the two are diagnosed separately.

For C3 CAN IRQ history, `Panda CAN IRQ retained` preserves the first pre-handler
record. New firmware also supplies a separate `Panda CAN IRQ context` through
the same bounded debug reader, including BTR/MCR, requested silent/loopback flags,
safety mode and DOS GPIO routing registers. The host joins the companion only
within its observed MCU epoch and with matching slot/MCU timestamps. GPIO register
state does not prove wiring or ACK behavior. Initialization phase 4 means the
safety configuration call returned, not that hardware initialization succeeded.
The 64-byte v1 snapshot and older host/firmware behavior remain compatible.

DOS CAN0 and CAN1 release a received mailbox only after its complete local copy,
before the existing forwarding and safety checks. Stock forwarding reuses that
canonical packet; permissions, payloads and the forwarding order are unchanged.
`CAN service replay v=1` retains bounded FIFO observations for both logical buses.
Its companion `stage_profile=1` line identifies the controller and logical bus,
recent completed ISR/critical maxima, and sampled copy/forward/safety/queue times.
RX timing samples one in 64 frames within one-second windows; `n=0` means no
current sample. Times include instrumentation and are not WCET or lost-frame
counts. These lines reuse the existing debug reader, without new onroad queries.

Defender vehicle-warning audio ownership travels over the existing `carStateSP`
stream. User options remain in Params; persisted audio routing is not authority.
Source validity, firmware support, controller epoch and the original short lease
are still checked before publishing `alertSound=none`. Missing/expired ownership
keeps comma audio available. HUD hold is diagnostic evidence, not a new steering
permission. Matching Panda firmware and an app restart are required for the new
MCU observations; PC replay does not establish the real C3 improvement.

### C3 Defender automatic offroad journal snapshots

After an onroad-to-offroad transition, this C3 FlexRay WIP saves the current
kernel journal and system journal under `/data/log/landrover-journal/capture-*/`.
The folder includes `kernel.log`, `journal.log`, and `metadata.json` linking the
observed route, bootlog, kernel boot ID, command results, and any missing bytes.
The collector uses a compact `--boot=<ID>` argument and `-k` for kernel records;
the original boot ID stays in metadata.
It requires either an explicit Defender selection or valid Defender CarParams
received during that drive. Initial offroad startup and other vehicles/devices
do not trigger a snapshot. No Panda connection or CAN command is added.

Saving runs in a background worker and is cancelled when onroad resumes. Each
command has a five-second read deadline and a 16 MiB input cap; each log retains
up to 1 MiB from its beginning and 1 MiB from its end, with an explicit gap marker.
Partial, failed, and interrupted captures are not reported as complete. Captures
are limited to one per 30 seconds, with one worker and no pending queue. The last
eight owned capture folders are retained (about 32 MiB plus metadata and one
in-progress folder); other log and recording folders are not deleted.

These are local diagnostic files, separate from rlog and the initial bootlog.
Wait for the saved-result log before rebooting when possible. Unexpected power
loss or a reboot before capture finishes can leave a partial snapshot. The feature
does not restore journals from earlier boots that were already lost. A folder
ending in `.partial` is interrupted even if its metadata says the data reads ended.

### Native capture failure provenance

FlexRay native diagnostics keep the first operational failure separately from
SPI counters, follow-up read errors, and shutdown cleanup. Fatal USB reads retain
the actual libusb code and native monotonic timestamp. Stream failures retain
the last real USB observation separately; a buffered remainder does not replace
that observation. A stream timeout is not automatically a USB disconnection.

The bounded stderr bridge forwards these records through the existing cloudlog
path. `errno_valid=0` means `observed_errno` is diagnostic context, not a verified
POSIX cause. Older records without the flag remain unverified. Normal socket/file
summaries do not replace the capture error. No USB probe, modem service change,
CAN command, SPI clock change, or additional retry is introduced by this logging.
