# Sources and licensing

The BL702 port includes modified upstream code. Keep file-level copyright
and license notices with their sources. No repository-wide license has been
selected for original project contributions or the [hardware designs](../hardware/pcb/).

The [EasyEDA Pro project](../hardware/pcb/BL702-DangoFBT.epro2) contains all
three boards. The [layout preview](../hardware/pcb/board-layouts.webp) combines
the project's embedded PCB previews, scaled independently for readability.

| Component | Source revision | Local use |
| --- | --- | --- |
| [Pico SDK](https://github.com/raspberrypi/pico-sdk/tree/98a542c1a62fb549ffb5d66a3e5892b06276b670) | `2.3.0` | Dock SDK and bundled CMSIS Core headers |
| [TinyUSB](https://github.com/hathach/tinyusb/tree/86ad6e56c1700e85f1c5678607a762cfe3aa2f47) | `86ad6e56` | Dock HID and vendor bulk interfaces |
| [Arm CMSIS-DAP](https://github.com/ARM-software/CMSIS-DAP/tree/1fd47bed772ea40923472c90dfe11516e76033ee) | `v2.1.2` | Dock command processing from `Firmware/Source/DAP.c`, Apache-2.0. The Dock supplies the PIO transport. |
| [Tracker](https://github.com/jitingcn/SlimeVR-Tracker-nRF/tree/a9b441ccec8a31f5f2903b17663e939a41c265ab) | `a9b441cc` | Adapted sources in [fork/tracker](../firmware/fork/tracker/) |
| [Receiver](https://github.com/jitingcn/SlimeVR-Tracker-nRF-Receiver/tree/109a4d26ac93e69bc326865fc741960ae13e828d) | `109a4d2` | Adapted sources in [fork/receiver](../firmware/fork/receiver/) |
| Receiver OTA utility | `cd18c5343013dbb24a5731f4a6cab2b10cda58c6` | [esb_ota.py](../tools/esb_ota.py), adapted to retry partial firmware-info replies |
| [VQF-C](https://github.com/jitingcn/vqf-c/tree/6d68ad6905bf278ae1b528736f9d3ffccf235e20) | `6d68ad6` | [MIT license](../firmware/fork/tracker/vqf-c/LICENSE) |
| [Bouffalo SDK](https://github.com/bouffalolab/bouffalo_sdk/tree/eba87edced5a03ce8bcad8cf6002494982f83a5f) | `eba87ed` | BSP, SDK drivers, CherryUSB, FreeRTOS and build tools. The port also adapts boot2 and examples. |
| [BL IoT SDK](https://github.com/bouffalolab/bl_iot_sdk/tree/edcf613f073d3ef7d2f290d7c285b69be35da75b) | `edcf613` | Prebuilt LMAC154 and BL702 RF libraries |

The tracker and receiver upstream projects supply [MIT](../licenses/LICENSE-MIT)
and [Apache 2.0](../licenses/LICENSE-APACHE) terms, subject to individual file
notices. The compatibility layer includes Zephyr headers with their own notices.
The application console reports the DangoFBT commit and branch when built
from Git. Use the build timestamp and image checksum to distinguish local builds.

The [VQF replay reference](../firmware/tests/reference/vqf/) preserves the
pre-optimization `vqf.c`, `vqf.h` and MIT license from local build `ec842f69fb`.
It is compiled only by the host replay test. Firmware uses the
[optimized implementation](../firmware/fork/tracker/vqf-c/).

[SDK setup](../tools/setup-sdks.sh) keeps the upstream checkouts outside the
tracked source tree. The [patch](../patches/bouffalo_sdk-local.patch) carries
the USB v1 changes and loader settings. Check the license files in each SDK
and its components before distributing compiled images or vendor binaries.
