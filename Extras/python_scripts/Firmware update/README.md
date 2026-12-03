# Firmware update (Shimmer3R, DEV-699)

Host-side tools for the Shimmer3R firmware update over USB-C: dock component `0x0C`, described in `docs/SHIMMER3R_FIRMWARE_UPDATE.md` §7. That document is in the open DEV-699 pull requests (#296 copy-install, #298 A/B slots) and not yet on `main`.

| File | What |
|---|---|
| `../Shimmer_common/shimmer_fw_update.py` | The update client, shared by every script that needs it. It covers: <ul><li>the dock protocol frames on the unit's COM port, and the update commands over them;</li><li>the image a host sends out of a release hex, for either flash layout;</li><li>test images that fail in one chosen way;</li><li>sending an image, with resume, and waiting through the reset for the outcome;</li><li>reading or erasing the update records through an ST-Link.</li></ul> |
| `test_fw_update_offline.py` | Its unit tests. They need no unit and run in `make -C Test/host test`. |

**Which image a host sends:**

- **A/B slots:** the build for the slot the unit is not running from. The capability reply names the running slot.
- **Copy-install:** the image at `0x08008000`.

`release_image()` picks the right one from either release file.

**Test images:** these are made from a real build by changing its header or adding 16 bytes of code, then recomputing the CRC:

- another version;
- a bad CRC;
- a wrong product, link address or magic;
- an image that hangs at start-up;
- an image that resets itself at start-up.

The suite that runs these against a unit (DEV-1667) will sit in this folder too.
