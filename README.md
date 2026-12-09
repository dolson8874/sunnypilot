# 🔐 Safety & Legal Disclaimer
 This repository is for research and development only.
 Use in live vehicles must comply with local laws and safety standards.
 Any damage or consequences are at the user’s responsibility.

<br><br>
# 🚘 This repository adds LAND ROVER vehicles to sunnypilot.

This README describes **`test/lrmaster-SP-wip`**, the Land Rover development branch for C3X and C4 with Defender CAN1 cruise and radar integration, Range Rover Vogue 2017 support, and Blendful lane position settings.
The pinned upstream master is **`3d8f211d4b2d7c4a981633783232c8ff8dbe402b`**
(sunnypilot **2026.003.000**, openpilot **0.11.3**).
The local C3 StarPilot TICI WIP has separate installation requirements.

| Published branch | Purpose |
| --- | --- |
| `lrmaster-SP` | Land Rover upstream-master integration for C3X and C4 |
| `test/lrmaster-SP-wip` | Defender WIP with CAN logging |
| `test/lrmaster-SP-flexraylog-v2-wip` | Defender WIP with the standalone FlexRay capture path |
| `lrmaster-SP-tici` | C3 base branch |
| `old/lrmaster-SP-flexraylog` | Legacy FlexRay implementation integrated with pandad |
| `lrmaster-SP-flexraylog-v2` | Standalone FlexRay capture for C3X and C4 |

### First install on C3X or C4

This branch targets **C3X or C4** with **AGNOS 19.9**. Run the commands in an offroad device shell with internet access. The device launcher uses `/data/openpilot`. Back up and move an existing installation out of that path before cloning. For an existing checkout of this WIP, use the update steps below.

```bash
cd /data &&
test ! -e openpilot && test ! -L openpilot &&
git clone --branch test/lrmaster-SP-wip --recurse-submodules https://github.com/dolson8874/sunnypilot.git openpilot &&
cd /data/openpilot &&
git log -1 --oneline --decorate &&
git submodule status --recursive
```

After the clone succeeds, reboot while offroad and wait for the startup build. The launcher runs SCons when the checkout has no `prebuilt` marker.

### Update from the device screen

While offroad, open **Settings → Software** on an installation whose Git origin is `dolson8874/sunnypilot`. Select `test/lrmaster-SP-wip` under **Target Branch**, check for an update, download it, and install it. Check the branch and commit after the restart.

### Update an existing WIP checkout from the shell

While offroad, check `git -C /data/openpilot status --short --branch` and `git -C /data/openpilot remote get-url origin`. Preserve local changes, including changes in submodules, before updating. Confirm the checkout is from `dolson8874/sunnypilot`.

```bash
cd /data/openpilot &&
test "$(git branch --show-current)" = "test/lrmaster-SP-wip" &&
git pull --ff-only origin test/lrmaster-SP-wip &&
git submodule sync --recursive &&
git submodule update --init --recursive &&
git log -1 --oneline --decorate &&
git submodule status --recursive
```

After a successful shell update, remove `/data/openpilot/prebuilt` before rebooting if native code, Params keys, CAN definitions, or message schemas changed. This lets the launcher rebuild the affected components.

### CAN logging and branch integration

This branch records physical CAN through pandad and loggerd. The Defender CAN1 cruise and radar inputs still require the compatible FPGA setup. Use `test/lrmaster-SP-flexraylog-v2-wip` for USB/SPI FlexRay capture and live FlexRay analysis in Cabana.

`git submodule update --init --recursive` checks out the exact submodule commits recorded by this branch.
Do not use `git submodule update --remote` to prepare a matching device checkout.
When integrating an upstream release, merge and publish the forked `panda` and `opendbc_repo`
commits first, then record their new pointers here. The commits must be reachable from the URLs in `.gitmodules`.
This branch integrates upstream master directly; it does not merge the release stabilization history first.
Source packages now live under `openpilot/`; use the repository root for SCons and dependency setup.
The upstream default AGNOS version is **19.9**. Actual comma-device and vehicle validation remains required.

Land Rover uses safety model **39** because upstream uses **35 for BYD**, **36 for Volvo**,
**37 for BMW**, and **38 for MG**. Upgrade the application and Panda firmware together.
Regenerate CarParams using the normal startup/fingerprinting process; do not reuse legacy Land Rover safety ID 35.
If automatic detection is unavailable, select **Land Rover Range Rover Vogue 2017** in Vehicle settings on C3X or use the **Range Rover 2017** settings page on C4.
The Range Rover keeps stock ACC and shows its set speed and following distance. Enable MADS and Range Rover MADS to start steering with stock ACC. Selecting following distance 4 releases MADS steering.
Pandad rejects a legacy Land Rover configuration that would otherwise select BYD safety.

This branch carries the matched Defender WIP host and safety implementation in its pinned `opendbc_repo` commit.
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
Use [First install on C3X or C4](#first-install-on-c3x-or-c4) for this WIP or [the update instructions](#update-from-the-device-screen) for an existing installation. For general sunnypilot setup, see [installation instructions](https://community.sunnypilot.ai/t/read-before-installing-sunnypilot/254), as well as a complete list of [Recommended Branch Installations](https://community.sunnypilot.ai/t/recommended-branch-installations/235).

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

## Defender LKAS engagement

In **Land Rover**, **Independent LKAS** defaults to **Off**, including existing installations
where this new setting has not been saved. Existing UEM On therefore enables the
new ACC link after restart; turn Independent LKAS On to retain button-only operation. With MADS and
**Unified Engagement Mode (UEM)** enabled, steering follows a valid stock ACC
activation. Braking disengages steering; releasing the brake alone does not
restart it. SET/RES must actually reactivate stock ACC. Explicit LKAS Off,
communication faults and the existing steering restrictions continue to apply.
A fresh LKAS Off→On permission is still required after startup or input loss.
With UEM Off, ACC activation alone cannot start steering.

Turn **Independent LKAS On** to retain LKAS-button-only engagement. This preserves
your stored UEM and brake settings. When ACC linking is selected, the effective
brake behavior is **Disengage**; the stored independent brake setting is retained.
Change the selector/UEM offroad and restart sunnypilot. C3/C3X MADS settings are
under **Steering → Customize MADS**; the compact C4 Land Rover page also exposes
the existing MADS/UEM/brake settings. This does not enable longitudinal control.

The host, opendbc safety rules and Panda firmware must match the branch's recorded
submodule commits. The FPGA CAN/SPI formats are unchanged. This mode has synthetic
host/native regression coverage; validation on a physical vehicle is still pending.

## Land Rover settings layout

Land Rover settings use the same categories across WIP branches. Only features
already supported by the branch/device are shown; empty categories are hidden.
C3/C3X use the list layout. C4 uses category cards, including a Steering card.
Vehicle selection, model selection and standard sunnypilot settings stay in place.

- Steering: Independent LKAS, vehicle-specific RR2017 MADS, and read-only guidance
  to the existing MADS configuration workflow. Engagement defaults and safety behavior remain.
  On C3/C3X, set MADS under **Settings → Steering**; set UEM and brake behavior under
  **Settings → Steering → Customize MADS**. On C4, configure these in **sunnylink**.
  The Land Rover menu does not edit the shared MADS/UEM/brake settings.
- Lane position: the existing preference editor and supported Blendful/model
  conditions, including the onroad touch entry and automatic return behavior.
- Radar/gear display and live screen recording appear only in the C3 TICI
  FlexRay WIP where those features are integrated.
- Data recording contains the three FlexRay options only in FlexRay branches.
- FPGA information appears only when existing preparation code supplies details;
  opening it does not program the FPGA.

Existing saved values are retained. The lane editor is shared with the driving
screen; moving the menu does not change lane offsets, steering or logging formats.
