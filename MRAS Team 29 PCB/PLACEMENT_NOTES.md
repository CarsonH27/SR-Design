# MRAS Team 29 — components physically placed on ONE board

This revision **places all 33 schematic components** from the user's owned Power and STM32 sheets onto the single 110 mm × 85 mm, four-layer board. The lower-right analog and lower-left TX areas are reserved for later teammate circuits, which remain blank schematic pages. No separate TX/RX daughterboard is intended.

## What is placed

- STM32L432KCU6 QFN32, 5 × 5 mm, 0.5 mm pitch, EP 3.45 × 3.45 mm (candidate KiCad footprint; manufacturer pad guidance and pin 33 exposed pad connection need a final check).
- AP2112K-3.3 and TPS7A2033 SOT-23-5 LDOs, associated capacitors, current and voltage divider resistors.
- 0603 passives and indicator LED.
- SWD 1 × 6 and OLED 1 × 4 header positions.
- USB-C body position **ONLY** (J1 is a conspicuous padless location marker, not a manufacturable USB connector footprint).
- Fuse F1 and two push-buttons SW1/SW2 with **candidate mechanical footprints**, not selected purchase part numbers.
- R20 is physically placed but DNP to prevent enabling coil power.

## Non-negotiable checks before manufacturing

1. **Replace J1 USB-C padless placeholder with the exact GCT USB4105-GF-A-120 land pattern and confirm pad mapping in the schematic.** It is deliberately marked non-fabrication.
2. Validate MCU center exposed pad (33), every pin number, and production package against the STM32 datasheet.
3. Select exact fuse and switch ordering part numbers; then update footprints.
4. Confirm all regulator pin mapping and decoupling requirements.
5. Run ERC, Update PCB from Schematic (F8), verify component footprints and connectivity, then DRC in your local KiCad. **No ERC/DRC was run here**.
6. No copper tracks, copper zones, stitching vias, ground plane, hole drills for mounts, or fab drawings are completed yet.
7. The transmitter/receiver/coil sheets are still not electrically implemented; TX coil power must stay disconnected until safe current limits are established.

All placement coordinates are in `PLACEMENT_COORDINATES.csv`. Schematic and PCB files use matching component references and hierarchical UUID paths for later F8 synchronization.
