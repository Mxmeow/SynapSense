# Enclosure

STEP files for the 3D-printed wrist case, in millimetres.
The parts keep the coordinates of the assembly they were exported from (around x = -3980 mm), so let the slicer drop them onto the bed.

| File | Part |
| --- | --- |
| `watch_body.step` | Watch body with strap bars. Expanded 1 mm across (0.5 mm per side) so the XIAO and LiPo fit with printing tolerance. |
| `bottom_cover.step` | Bottom cover, easy-release version. |
| `reset_plunger.step` | Plunger for the reset-button hole. |
| `usb_cover.step` | Plug for the USB-C opening. |

The body has two holes in the top, one on each side of the USB-C port:

- **Reset hole** (1.96 x 2.96 mm), over the XIAO's `RST` button. Press once to restart the board; double-press quickly to enter the bootloader, which recovers a failed upload.
- **LED hole** (same size, mirrored 5.68 mm to the other side of the USB-C centre), over the `USR` RGB LED, so the alert patterns (REQUIREMENTS.md section 5) are visible.
  It replaces the original light window, two 1 x 1 mm pockets that left 0.16 mm of plastic over the LEDs and barely let light through on an opaque print; a 0.26 mm remnant of one pocket stays on the underside at the hole edge.
