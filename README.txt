MRAS Team 29 PCB
ECE 49595 | Purdue University | Material Response Analysis System
Project Overview
MRAS uses electromagnetic induction to identify materials without damaging them. The transmitter generates an excitation signal, the receiver measures the response from the material, and the STM32 processes the received signal for material classification and display.

The KiCad project is organized into separate schematic sheets so each team member can work on their own circuit while using one shared PCB.
Getting Started
1. Extract the entire ZIP file.
2. Open MRAS_Team29_OnePCB.kicad_pro in KiCad 9.
3. Open the Schematic Editor and double-click the sheet for your subsystem.
4. Keep the custom symbol and footprint libraries in the project folder.
Schematic Organization
Sheet	Owner / responsibility	Description
01_Power_5V_3V3	Carson / Power	USB 5 V input and analog/digital 3.3 V power distribution.
02_STM32_Integration	Carson / Signal Processing	STM32, ADC input and system integration.
03_Jon_Transmitter	Jon	AD9833 waveform generation, filtering and amplifier circuit.
04_Doug_Receiver	Doug	Receive coil bias, MCP6022 buffer and output to the STM32.
05_Peter_CoilsPeter	External TX and RX coil interfaces.


Jon and Doug should make changes inside their respective sheets. Coordinate changes to shared power nets, hierarchical sheet pins and coil connections before modifying the root schematic. Do not create separate PCB projects for these sheets.
System Interfaces
Signal	Description
+5V_SYS	Main 5 V supply.
+3V3_D	Digital 3.3 V supply.
+3V3_A	Analog 3.3 V supply.
GND	Common ground.
TX_SCLK, TX_SDATA, TX_FSYNC	AD9833 control signals; MCU pin mapping pending.
TX_MCLK	AD9833 master clock; source pending.
TX_WAVE_OUT	Transmitter waveform output; coil driver connection pending.
TX_COIL_A/B	External transmit coil interface; driver and connector pending.
RX_COIL_A/B	External receive coil interface (530 nH reference).
RX_OUT_3V3	Buffered receiver output to the STM32 ADC network.


The target excitation frequency is 100 kHz. The receiver uses a 10 kΩ/10 kΩ divider for a nominal 1.65 V bias, an MCP6022 unity-gain buffer and a 1 kΩ series output resistor. The existing STM32 ADC divider (3.3 kΩ/4.7 kΩ) remains in place and should be reviewed because the updated receiver operates at 3.3 V rather than 5 V.
Firmware / Signal Processing Code
The MRAS project also includes a firmware workstream owned by Carson. Its purpose is to acquire the amplified receiver signal using the STM32 ADC, extract signal features, calibrate reference materials, classify unknown samples, and report results.

The bench prototype has used the NUCLEO-L031K6; the planned PCB uses the STM32L432KC. Confirm the firmware target and ADC, timer, DMA and UART pin assignments before transferring the prototype code to the final board. The intended excitation frequency is 100 kHz.

For the firmware handoff, include the complete STM32 project (source, headers, configuration and build files), with build/flash instructions and the serial command list. Keep firmware separate from the KiCad files in a Firmware/ folder.

Packaging status: No firmware source or STM32 project files were found in the supplied PCB archive. The firmware must be added separately; the actual implementation, build procedure and commands have not been verified against source code.
Remaining Work
- [ ] Jon: confirm AD9833 clock and SPI connections, amplifier unit assignment (U21), and transmit coil driver requirements.
- [ ] Doug: verify receiver bias, feedback, unused amplifier configuration and output signal on the bench.
- [ ] Carson: review ADC scaling and input protection; finalize MCU pin assignments and firmware interfaces.
- [ ] Carson: add the firmware project and verify build, flashing, ADC acquisition, calibration and classification on the final hardware.
- [ ] Peter: finalize coil connectors, component footprints and physical integration.
- [ ] Run schematic ERC, update PCB from schematic (F8), complete placement and routing, and run DRC before fabrication.
Supporting Files
- MERGE_NOTES.md: electrical assumptions and integration details.
- HIERARCHICAL_INTERFACES.csv: current sheet interface definitions.
- BOM_YOUR_SECTION_ONLY.csv: existing partial BOM, not the complete team BOM.
- PLACEMENT_NOTES.md and PLACEMENT_COORDINATES.csv: previous PCB placement information.
- References/: original transmitter schematic, receiver image and original project uploads.
- MRAS_Combined_Schematic_Overview.png: schematic overview for reference.
Current Status
This is a shared schematic integration draft for the intended four-layer PCB. The PCB layout is still the previous placement-only version; the new transmitter and receiver circuits have not been placed or routed. ERC and DRC have not been completed. The original transmitter and receiver references are retained for comparison. Receiver ownership follows the current sheet naming; confirm with the team if needed.
