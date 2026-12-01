# Electrical merge / verification notes

## Team ownership and change log

**Power and STM32 (integration team).** Original `01_Power_5V_3V3` unchanged. `02_STM32_Integration` keeps 3.3k series + 4.7k shunt ADC voltage divider. Its pin renamed `RX_OUT_5V` to `RX_OUT_3V3` to match the receiver screenshot. The divider means a 3.3V buffer swing reaches only ~1.94V ADC, and the 1.65V offset becomes about 0.97V ADC. Reduces ADC swing; evaluate before final build. TX PWM/enable/fault/DAC nets from the earlier concept are still MCU-page labels, NOT an actual AD9833 SPI map.

**Jonathan transmitter.** Used all 59 wires, all 14 junctions, and all 22 donor symbol instances as input, except the original power symbols were converted to local `+3V3_A` and `GND` net labels so they follow shared board power nets. Imported AD9833, L/C stages, MCP6022 amplifier/power. Reference prefixes are unique. Original separate `U2` amplifier / `U3` power unit were assigned to the same **U21** device in merged schematic: this is an explicit *correction assumption* that must be confirmed by Jonathan. Full output net `V_out` renamed/exposed as `TX_WAVE_OUT`. A real waveform generator needs **AD9833 MCLK, SCLK, SDATA, FSYNC** connected to appropriate driving circuits/MCU GPIOs; the donor leaves them unconnected. The old direct GPIO PWM coil-driver interface is not equivalent to the AD9833 circuit. TX_COIL_A/B are held unconnected inside the TX source sheet until a current-rated coil driver is designed. Never drive the TX coil directly from the AD9833/MCP6022 output without verified coil impedance, drive voltage/current, and thermal loading.

**Receiver (from uploaded image).** Image labels two different amplifier types, `MCP6022` and `OP07`. This design uses MCP6022 only because it is the explicit chosen 3.3V-capable device and is available in the donor's schematic symbols. `R7` 10k / `R3` 10k in image became `R40` / `R41` 10k to avoid colliding with existing PCB references. `R1` 1k became `R42` 1k. Coil shown at 530nH is `L40` on sheet 05; outside PCB BOM. Supply from analog +3V3_A and GND. Image only uses one opamp of a dual MCP6022: U40B is tied to the 1.65 V bias node as an unloaded follower to avoid leaving that opamp floating. **Feedback and reference wiring require bench and ERC verification.** MCU ADC pin must not exceed VDD/VDDA by more than allowed manufacturer absolute maximum and should include appropriate input protection and anti-alias filtering if needed.

**Off-PCB coils.** L40 reference symbol is not a PCB part. There is NO real coil connector footprint on sheet 05; designing one and assigning physical pin numbers is mandatory. TX coil shown only as reserved hierarchical nets. Measurement of the RX 530nH coil at 100kHz should also include resistance, parasitics, induced voltage, and common-mode noise.

## Native KiCad model / status

This ZIP is a merged KiCad **schematic draft**, NOT a fabrication-ready physical board. `MRAS_Team29_OnePCB.kicad_pcb` remains the previous board, with no extra TX/RX placement/traces. Run KiCad schematic hierarchy validation, ERC, symbol pin and footprint review, Update PCB from Schematic (F8), route, DRC and fab check on a local machine. In particular review whether old `U2`/`U3` donor references were intentionally different packages; this merge assumes one U21 package.

## Interface mapping

| Hierarchical net | Source | Destination / status |
| --- | --- | --- |
| +3V3_A | Power sheet | STM32, TX AD9833 and RX MCP6022 |
| GND | Power sheet | common board ground |
| TX_SCLK / TX_SDATA / TX_FSYNC / TX_MCLK | Jonathan AD9833 inputs | **not yet mapped to STM32 or oscillator** |
| TX_WAVE_OUT | Jonathan AD9833 + amplifier stage | **not yet connected to power coil driver** |
| TX_COIL_A/B | reserved TX interface | Off-board TX coil connection remains to be designed |
| RX_COIL_A | receiver 1.65V bias | external L40 receiver coil end A |
| RX_COIL_B | receiver MCP6022 + input | external L40 receiver coil end B |
| RX_OUT_3V3 | receiver 1k series R42 | existing STM32 3.3k/4.7k ADC divider |
