## Team circuit locations

Jon: sheet 03, Jon_Transmitter. Doug: sheet 04, Doug_Receiver (receiver screenshot assigned to Doug based on the requested naming; confirm ownership). Both are separate editable sheets. Shared coil interfaces are on sheet 05.

# MRAS Team 29 | merged hierarchical schematic | 2026-11-30

Open **MRAS_Team29_OnePCB.kicad_pro** with KiCad 9 or later and open the root schematic.

All five sections are sheets of ONE intended four-layer PCB, **not separate boards**:

1. `01_Power_5V_3V3.kicad_sch`: original power schematic, unchanged.
2. `02_STM32_Integration.kicad_sch`: original microcontroller system, with receiver label renamed to RX_OUT_3V3. Existing 3.3k/4.7k ADC divider retained.
3. `03_Jon_Transmitter.kicad_sch`: source circuit transplanted from `Snr_Design_Jonathan.kicad_sch`. Original wires retained; device references adjusted to avoid global collisions. Separate AD9833 SPI/MCLK and waveform output hierarchical ports added.
4. `04_Doug_Receiver.kicad_sch`: ELECTRICALLY REDRAWN from supplied receiver screenshot: a 3.3 V 10k/10k mid-bias, MCP6022 unity buffer, 1k series output. U40B safely tied as unloaded unity buffer. RX coil lives on sheet 05.
5. `05_Coils_ADD_LATER.kicad_sch`: 530nH external receive coil L40 represented symbolically (on_board=no, in_bom=no). TX coil and both physical connectors remain unfinalized.

**Source records**, including both complete unmodified ZIP uploads, are in `References/Original_Uploads/` and the provided receiver image is in `References/`. See `MERGE_NOTES.md` for critical electrical limitations.

## Important: not production ready

The existing `.kicad_pcb` is copied unchanged, and was previously a **placement-only** work in progress. New TX/RX components were NOT placed or routed on the PCB. KiCad F8 update, ERC, schematic review, DRC, all PCB pads/footprints, clocking, coil driver, current limits, and firmware connectivity remain unfinished. No automated KiCad ERC/DRC ran here because `kicad-cli` is unavailable.

The uploaded transmitter omitted AD9833 SPI and MCLK connections; the imported sheet exposes them but does **not** pretend they are connected to any selected STM32 pins. AD9833 analog waveform output is **not** tied directly to the TX low-impedance coil. The old MCU PWM/enable/fault GPIO labels remain in the STM32 page as legacy unconnected interface proposals, not a completed driver.
