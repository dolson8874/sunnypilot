# 🔐 Safety & Legal Disclaimer
 This repository is for research and development only.
 Use in live vehicles must comply with local laws and safety standards.
 Any damage or consequences are at the user’s responsibility.

<br><br>
# 🚘 This repository adds LAND ROVER vehicles to sunnypilot.

This README describes **`lrmaster-SP`**, the Land Rover branch for C3X and C4 with Defender CAN1 cruise and radar integration, Range Rover Vogue 2017 support, and Blendful lane position settings.
The pinned upstream master is **`3d8f211d4b2d7c4a981633783232c8ff8dbe402b`**
(sunnypilot **2026.003.000**, openpilot **0.11.3**).
The comma three uses `lrmaster-SP-tici` with separate StarPilot AGNOS installation requirements.

| Published branch | Purpose |
| --- | --- |
| `lrmaster-SP` | Land Rover upstream-master integration for C3X and C4 |
| `test/lrmaster-SP-wip` | Defender WIP with CAN logging |
| `test/lrmaster-SP-flexraylog-v2-wip` | Defender WIP with the standalone FlexRay capture path |
| `lrmaster-SP-tici` | C3 with StarPilot AGNOS 20.5.5 |
| `old/lrmaster-SP-flexraylog` | Legacy FlexRay implementation integrated with pandad |
| `lrmaster-SP-flexraylog-v2` | Standalone FlexRay capture for C3X and C4 |

### First install on C3X or C4

This branch targets **C3X or C4** with **AGNOS 19.9**. Run the commands in an offroad device shell with internet access. The device launcher uses `/data/openpilot`. Back up and move an existing installation out of that path before cloning. For an existing checkout of this branch, use the update steps below.

```bash
cd /data &&
test ! -e openpilot && test ! -L openpilot &&
git clone --branch lrmaster-SP --recurse-submodules https://github.com/dolson8874/sunnypilot.git openpilot &&
cd /data/openpilot &&
git log -1 --oneline --decorate &&
git submodule status --recursive
```

After the clone succeeds, reboot while offroad and wait for the startup build. The launcher runs SCons when the checkout has no `prebuilt` marker.

### Update from the device screen

While offroad, open **Settings → Software** on an installation whose Git origin is `dolson8874/sunnypilot`. Select `lrmaster-SP` under **Target Branch**, check for an update, download it, and install it. Check the branch and commit after the restart.

### Switch from the WIP branch

From a clean checkout of `test/lrmaster-SP-wip`, select `lrmaster-SP` in the software updater or switch using SSH. Preserve any local changes before switching.

```sh
cd /data/openpilot &&
git fetch --no-recurse-submodules origin &&
git switch lrmaster-SP
```

Then run the shell update below to align the submodules and check the version.

### Update an existing checkout from the shell

While offroad, check `git -C /data/openpilot status --short --branch` and `git -C /data/openpilot remote get-url origin`. Preserve local changes, including changes in submodules, before updating. Confirm the checkout is from `dolson8874/sunnypilot`.

```bash
cd /data/openpilot &&
test "$(git branch --show-current)" = "lrmaster-SP" &&
git pull --ff-only origin lrmaster-SP &&
git submodule sync --recursive &&
git submodule update --init --recursive --checkout &&
git log -1 --oneline --decorate &&
git submodule status --recursive
```

After a successful shell update, remove `/data/openpilot/prebuilt` before rebooting if native code, Params keys, CAN definitions, or message schemas changed. This lets the launcher rebuild the affected components.

### CAN logging and branch integration

This branch records physical CAN through pandad and loggerd. The Defender CAN1 cruise and radar inputs still require the compatible FPGA setup. Use `lrmaster-SP-flexraylog-v2` for USB/SPI FlexRay capture and live FlexRay analysis in Cabana.

`git submodule update --init --recursive --checkout` checks out the exact submodule commits recorded by this branch.
Do not use `git submodule update --remote` to prepare a matching device checkout.
The Land Rover submodules are pinned by commit; their branch hints are omitted on this branch.
When integrating an upstream release, merge and publish the forked `panda` and `opendbc_repo`
commits first, then record their new pointers here. The commits must be reachable from the URLs in `.gitmodules`.
This branch integrates upstream master directly; it does not merge the release stabilization history first.
Source packages now live under `openpilot/`; use the repository root for SCons and dependency setup.
The upstream default AGNOS version is **19.9**. Actual comma-device and vehicle validation remains required.

Land Rover uses safety model **39** because upstream uses **35 for BYD**, **36 for Volvo**,
**37 for BMW**, and **38 for MG**. Upgrade the application and Panda firmware together.
Regenerate CarParams using the normal startup/fingerprinting process; do not reuse legacy Land Rover safety ID 35.
If automatic detection is unavailable, select **Land Rover Range Rover Vogue 2017** using the existing vehicle selection settings.
The Range Rover keeps stock ACC and shows its corrected cluster set speed separately from the control target. Use standard MADS/UEM and brake options; with ACC off, CANCEL releases steering. There is no separate Range Rover MADS toggle.
Pandad rejects a legacy Land Rover configuration that would otherwise select BYD safety.

This branch carries the matched Defender host and safety implementation in its pinned `opendbc_repo` commit.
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
Use [First install on C3X or C4](#first-install-on-c3x-or-c4) for this branch or [the update instructions](#update-from-the-device-screen) for an existing installation. For general sunnypilot setup, see [installation instructions](https://community.sunnypilot.ai/t/read-before-installing-sunnypilot/254), as well as a complete list of [Recommended Branch Installations](https://community.sunnypilot.ai/t/recommended-branch-installations/235).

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
