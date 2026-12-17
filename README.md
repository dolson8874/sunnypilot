# 🔐 Safety & Legal Disclaimer
 This repository is for research and development only.
 Use in live vehicles must comply with local laws and safety standards.
 Any damage or consequences are at the user’s responsibility.

<br><br>
# 🚘 This repository adds LAND ROVER vehicles to sunnypilot.

This README describes **`lrmaster-SP-tici`**, the Land Rover branch for comma three (TICI).

The C3 uses **StarPilot AGNOS 20.5.5** as its operating system. The application, UI, model manager, and vehicle integration come from sunnypilot. This port also brings StarPilot’s AR0231 camera support into sunnypilot’s camera service.

### First install on comma three

Keep the device powered with the vehicle cable disconnected while preparing the app and checking the first boot.

#### 1. Install or update StarPilot AGNOS

Follow the [StarPilot installation and update instructions for comma three](https://wiki.firestar.link/software/starpilot/) to prepare the operating system. After the OS reboots, connect over SSH and check:

```sh
cat /VERSION
```

Continue when the output is `20.5.5`. This branch expects that exact C3 version. Check the selected StarPilot release if the output differs. The sunnypilot launcher verifies the device model and OS version before starting the app.

#### 2. Download and activate sunnypilot

Clone to a separate directory and verify the checkout before moving the active app:

```sh
git clone --recurse-submodules --branch lrmaster-SP-tici \
  https://github.com/dolson8874/sunnypilot.git /data/openpilot-tici-staged &&
cd /data/openpilot-tici-staged &&
python3 openpilot/common/hardware/comma/starpilot_agnos.py &&
git submodule status --recursive
```

The submodule status lines should begin with a space, indicating the recorded commits are checked out. Before installing the new checkout at `/data/openpilot`, back up the current app path and startup script:

```sh
(
  set -e
  cd /data
  test -x openpilot-tici-staged/launch_openpilot.sh
  backup=$(mktemp -d /data/sunnypilot-backup.XXXXXX)
  if [ -e continue.sh ] || [ -L continue.sh ]; then
    cp -a -- continue.sh "$backup/continue.sh"
  fi
  if [ -e openpilot ] || [ -L openpilot ]; then
    mv -T -- openpilot "$backup/openpilot"
  fi
  if ! mv -T -- openpilot-tici-staged openpilot; then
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

If an existing script already starts the app this way, keep it. If the standard script is missing or points to another directory, save the example as `/data/continue.sh` and run `chmod +x /data/continue.sh`. If your device uses custom A/B slot conditions or test settings, preserve those and change only the applicable app working directory to `/data/openpilot`. An old path in this script can leave the device on the StarPilot splash screen.

Run `bash -n /data/continue.sh`, then reboot while the vehicle cable is disconnected. The launcher builds the checkout when there is no `prebuilt` marker. Wait for the sunnypilot UI to open. If it stays on the splash, connect over SSH and check the app path, the startup script, and the startup log with `tmux capture-pane -p -t comma -S -100` or `journalctl -u comma.service -b --no-pager`.

On C3, pandad selects the internal DOS USB port and checks the matching firmware signature and protocol. The first bench launch may update the internal Panda firmware. Retain a known-compatible Panda image for rollback as well as the previous app backup.

### Update an existing C3 checkout

From the already active checkout:

```sh
cd /data/openpilot &&
test "$(git branch --show-current)" = "lrmaster-SP-tici" &&
git pull --ff-only origin lrmaster-SP-tici &&
git submodule sync --recursive &&
git submodule update --init --recursive --checkout &&
git submodule status --recursive
```

For the first switch from `test/lrmaster-SP-tici-wip` or the older AGNOS 12.8 checkout, use the first-install procedure to verify AGNOS 20.5.5 and prepare a separate app checkout. Keep the previous app and its compatible OS available for recovery. The in-app updater does not perform this first switch. A source update on the same active path keeps the boot script in place. For a manual update that changes native code or message schemas, remove the `prebuilt` marker after the update succeeds and reboot while offroad to run the normal build. To build the Panda and pandad targets explicitly, run:

```sh
scons -u -j2 openpilot/selfdrive/pandad/pandad \
  panda/board/obj/panda.bin.signed panda/board/obj/bootstub.panda.bin
```

The software updater stages this branch's app updates in `/data/safe_staging_starpilot`. An update that changes the AGNOS retention policy requires a separately verified checkout. The operating system and boot slots are managed through the StarPilot OS installation tools.

### Set up an NVMe SSD for C3 logs

On comma three with StarPilot AGNOS 20.5.5, mount a detected NVMe SSD at `/data/media` to store route logs under `/data/media/0/realdata`. Do the setup over SSH while offroad. Mounting here also changes where the app sees other media data, including downloaded models and maps. Back up any data you need from `/data/media` before mounting the SSD. The internal files stay on the device and reappear when the SSD is unmounted.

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

### KA4 CAN FD bench setup on C3

For a compatible Kia Carnival KA4 with Smart Cruise Control, select **Kia Carnival 2022-24** in Vehicle settings, connect a compatible external Red Panda, and reboot offroad. Use the connector specified for your market and variant. The catalog lists Hyundai A for 2022–24 and Hyundai K for the 2023 China-only entry. Confirm the exact model and harness before connecting vehicle CAN. The menu entry uses the `KIA_CARNIVAL_4TH_GEN` platform. Newer or facelift/HEV variants need separate identification.

In this mode the Red Panda is the sole vehicle CAN interface and `pandad` uses the existing Hyundai CAN FD safety mode. The internal DOS Panda stays silent and handles the C3 fan and camera IR. The app checks the external board when it is first connected, including after boot. To prepare an H7 firmware update, disconnect the Red Panda from the vehicle CAN harness and select **Settings → Developer → Red Panda Firmware → Prepare**. Leave it connected by USB or connect it within five minutes. The app applies the signed image built with this checkout when it confirms a firmware mismatch. The offroad alert reports progress and failures. After verification, reconnect vehicle CAN to proceed with normal startup. A lost CAN Panda session requires an offroad restart. To return to the internal Panda, clear the KA4 selection and reboot offroad.

With ignition detected and onroad initialization complete, `pandad` applies Hyundai CAN FD safety automatically. The rlog reports `KA4 Red Panda: Hyundai CAN FD safety active` after the Panda reports the expected safety model and parameter. A safety write or verification failure ends the session and requires an offroad restart.

With ignition detected and onroad initialization complete, `pandad` applies Hyundai CAN FD safety automatically. The rlog reports `KA4 Red Panda: Hyundai CAN FD safety active` after the Panda reports the expected safety model and parameter. A safety write or verification failure ends the session and requires an offroad restart.

This path requires hardware bench validation with a CAN FD-capable harness before use on a vehicle.

### CAN logging and branch integration

This branch records physical CAN through pandad and loggerd. The Defender uses Classic CAN on the Panda, including the FPGA link at CAN1 800 kbps. Use the compatible FPGA and harness configuration. Use `lrmaster-SP-flexraylog-v2` for USB/SPI FlexRay capture and live FlexRay analysis in Cabana.

`git submodule update --init --recursive --checkout` checks out the exact submodule commits recorded by this branch.
Do not use `git submodule update --remote` to prepare a matching device checkout.
The Land Rover submodules are pinned by commit; their branch hints are omitted on this branch.
When integrating an upstream release, merge and publish the forked `panda` and `opendbc_repo`
commits first, then record their new pointers here. The commits must be reachable from the URLs in `.gitmodules`.
This branch integrates upstream master directly; it does not merge the release stabilization history first.
Source packages now live under `openpilot/`; use the repository root for SCons and dependency setup.
This branch requires StarPilot C3 AGNOS 20.5.5. C3 devices that stay on AGNOS 12.8 use [`old/lrmaster-SP-agnos12.8-tici`](https://github.com/dolson8874/sunnypilot/tree/old/lrmaster-SP-agnos12.8-tici).

Land Rover uses safety model **39** because upstream uses **35 for BYD**, **36 for Volvo**,
**37 for BMW**, and **38 for MG**. Upgrade the application and Panda firmware together.
Regenerate CarParams using the normal startup/fingerprinting process; do not reuse legacy Land Rover safety ID 35.
Pandad rejects a legacy Land Rover configuration that would otherwise select BYD safety.

The pinned `opendbc_repo` retains the Defender WIP implementation and adds Range Rover Vogue 2017. Select **Land Rover Range Rover Vogue 2017** in Vehicle settings if automatic detection is unavailable. The Range Rover keeps stock ACC and shows its set speed and following distance. Enable MADS and Range Rover MADS to start steering with stock ACC. CANCEL turns off stock ACC while it is engaged. After ACC is off, a separate CANCEL press releases MADS steering, including when steering is paused. The following-distance setting only controls stock ACC spacing.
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
Use [First install on comma three](#first-install-on-comma-three) or [Update an existing C3 checkout](#update-an-existing-c3-checkout) for this branch. For general sunnypilot setup, see [installation instructions](https://community.sunnypilot.ai/t/read-before-installing-sunnypilot/254), as well as a complete list of [Recommended Branch Installations](https://community.sunnypilot.ai/t/recommended-branch-installations/235).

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

## Land Rover MADS and stock cruise

Defender and Range Rover Vogue 2017 follow the standard sunnypilot MADS/UEM and
brake settings. The separate Independent LKAS and Range Rover MADS switches have
been removed; their legacy Params are retained for migration. On C3/C3X, use
**Settings → Steering → Customize MADS**. On C4, configure MADS/UEM in **sunnylink**.
Saved session/safety policy changes require a restart. Stock ACC still controls
acceleration and braking; longitudinal control is not enabled by this update.

Defender LKAS button requests wait briefly for matching fresh Panda permission.
A valid stock ACC activation can engage steering when UEM is enabled; startup or
communication recovery while ACC is already on is not a new request. Brake behavior
remains selectable. Supported non-enabling HUD reports can preserve an existing
lateral session but cannot initiate one. Existing safety and minimum-speed limits
remain. RR2017 uses its standard UEM/CANCEL policy and separates stock target speed
from the corrected cluster display. Application, opendbc safety headers and actual
Panda firmware must match; the normal rebuild must include the pinned opendbc header.

## Land Rover settings and firmware maintenance

The Land Rover menu contains lane position, the optional read-only Defender gear
display, manual screen recording, and Defender FPGA maintenance. Vehicle/model
selection and standard sunnypilot settings remain in their existing locations.
Radar marker overlays and marker diagnostics remain exclusive to the C3 FlexRay WIP.
The CAN radar DBC and read-only decoder remain available independently of SPI logging.

Screen recording defaults to Off, persists across reboots and uses the existing
bounded recorder with one-minute clips in one route folder, metadata, quota cleanup,
and limited recovery after encoder failures. These branches offer Off/On only;
there is no marker-auto mode. Recording a screen does not prove that radar or control
outputs are correct. Actual device performance still requires verification.

Defender FPGA 2.0.0/build 2, the pinned relay1 helper and the aarch64 programming tool
are bundled with the branch and its opendbc submodule. Use **Land Rover → FPGA Update**
while Offroad. Connect the board's Micro USB (5-pin) data port to comma USB2 with a
USB-C to USB-A adapter. Start update searches again, requires confirmation of the
selected board, then performs writing, independent readback verification and reboot.
Image/helper/tool hashes, USB ownership and current maintenance checks remain mandatory.
C3/C3X use the inline updater; C4 uses a compact page with the same worker and checks.
A successful local write/readback is distinct from a fresh matching firmware identity
received on the next normal Onroad session. No automatic FPGA programming is performed.
Physical USB/JTAG/flash/boot behavior on each device is not established by host tests.

TICI keeps its external Red Panda support and restores the C3 hwmon peripheral power source; Panda raw health is unchanged.
