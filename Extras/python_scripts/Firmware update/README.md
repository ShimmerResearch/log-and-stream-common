# Firmware update (Shimmer3R, DEV-699 and DEV-1178)

Host-side tools and tests for the Shimmer3R firmware update, over two links:

- **USB-C:** dock component `0x0C`, described in `docs/SHIMMER3R_FIRMWARE_UPDATE.md` §7. That document is in the open DEV-699 pull requests (#296 copy-install, #298 A/B slots), not yet on `main`.
- **Bluetooth Classic and BLE:** opcodes `0xE2`-`0xE8`, described in `docs/SHIMMER3R_FIRMWARE_UPDATE_BLUETOOTH.md`. That document is in the open DEV-1178 pull request (#303), not yet on `main`.

All the testing for these is tracked in DEV-1667.

| File | What |
|---|---|
| `../Shimmer_common/shimmer_fw_update.py` | The update client, shared by every script that needs it. See below. |
| `test_fw_update_offline.py` | Unit tests for the image handling, the USB commands and the dock frames. They need no unit and run in `make -C Test/host test`. |
| `test_fw_update_bt_offline.py` | Unit tests for the Bluetooth commands and the host's retry rules. They run against the document's own bytes and a simulated unit, and also run in `make -C Test/host test`. |

**What the client does**

- **USB:** the dock protocol frames on the unit's COM port, and the update commands over them.
- **Bluetooth:** each command at its fixed length with its CRC-16, and every reply shape in every reply-CRC mode. It follows the host rules:
  - resend after result 17;
  - when nothing answers, reconnect and read the status;
  - after three retries, abort.

  It works over any serial-like link: the paired Classic COM port, or `Test/hil/rig/ble.BleSerial` for BLE.
- **Choosing the image:** the image a host sends out of a release hex, for either flash layout.
- **Test images:** images that fail in one chosen way.
- **Running an update:** sending an image, with resume, and waiting through the reset for the outcome.
- **ST-Link:** reading or erasing the update records.

**Which image a host sends**

- **A/B slots:** the build for the slot the unit is not running from. The capability reply names the running slot.
- **Copy-install:** the image at `0x08008000`.

`release_image()` picks the right one from either release file.

**Test images.** These are made from a real build by changing its header or adding 16 bytes of code, then recomputing the CRC:

- another version;
- a bad CRC;
- a wrong product, link address or magic;
- an image that hangs at start-up;
- an image that resets itself at start-up.

The bench suite that runs these against a unit (DEV-1667) will sit in this folder too.
