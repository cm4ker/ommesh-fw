# Pro Micro Companion identity recovery

This applies only to physical nRF52840 Pro Micro Companion boots. The legacy
Companion identity pair (0x7B000 / 0x7C000) is read-only. The ordinary current
pair is 0x8F000 / 0x90000; the former 0x9C000 / 0x9D000 pair still loads. A
stale ASM log shared by Companion and Repeater is not a trusted key source.

When no identity can be selected safely, this build stays in USB recovery
instead of starting LoRa or BLE. Open a normal USB CDC serial terminal and
press Enter for status; it will neither emit keys nor automatically alter
storage. To enter the UF2 bootloader without erasing flash, close the terminal
and use an explicit 1200-baud USB touch (open the correct Pro Micro CDC port at
1200, assert DTR, then close; the usual double RESET is the physical
alternative).

If you are intentionally repurposing a board (for example, switching from
Repeater, Meshtastic, or another firmware) and want to start fresh with a new
random key, type `reset` and press Enter in the USB serial terminal: this
explicitly wipes all Companion/migration storage sectors and reboots into
clean first-boot provisioning. Standard `CMD_FACTORY_RESET` wipes the same
regions. In-place OTA updates using `MCRS-LNT` evacuated storage continue to
boot normally even while `0x8F000` still holds OTA staging bytes until
`mc_companion_lnt_take_back()` reclaims it.

Keep the old backup untouched and verify that it came from the same
physical node and Companion role. To regain the old tools, reinstall the
matching application-only UF2 (no full erase, no settings/bootloader blocks).
Export or restore the identity/settings backup using that firmware's
supported workflow, or have the owner restore the affected flash backup with
a suitable programmer if its identity sectors are physically damaged. Verify
the public identity against the previous recorded public identity before
going back on-air. An application UF2 alone cannot recreate a missing key.
If there is no verified same-device backup, leave recovery in place; do not
write a guessed key, copy an unrelated node's identity, or erase storage.
