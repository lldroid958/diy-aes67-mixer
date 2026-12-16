# Gigabit Ethernet & AES67 Bring-Up Guide (`CH32H417`)

This guide covers the hardware wiring, PCB layout rules, clock tree discipline, and 4-stage firmware bring-up pipeline to run **1000BASE-T Gigabit Ethernet** and **AES67** (`PTPv2` + `RTP L24` + `SAP/SDP`) on the **WCH `CH32H417`**.

---

## 1. Hardware Wiring: `CH32H417` to `1 Gbps` RGMII PHY

The `CH32H417` integrates an internal `10/100M` PHY, so **1000BASE-T Gigabit** requires connecting its **RGMII MAC interface** to an external Gigabit PHY (`TI DP83867IR` or `Realtek RTL8211F`). **Use the `CH32H417QEU6` (QFN128) package** to ensure sufficient GPIOs for full RGMII + `SAI` + `SPI1/2` + `I2C1`.

- **RGMII Data & Clocks (`12` signals):**
  - `TXD[3:0]`, `TX_CTL` (`TX_EN`), `TXC` (`GTX_CLK`, `125 MHz`) from `CH32H417` → PHY.
  - `RXD[3:0]`, `RX_CTL` (`RX_DV`), `RXC` (`125 MHz`) from PHY → `CH32H417`.
  - **PCB Layout Rule:** Length-match `TXD[3:0]`/`TX_CTL` within `±50 mil` (`±1.27 mm`) of `TXC`, and `RXD[3:0]`/`RX_CTL` within `±50 mil` of `RXC` (`50 Ω` single-ended trace impedance). Enable the PHY's internal `2 ns` RGMII clock delay (`RGMII-ID` mode via bootstrap resistors or MDIO).
- **Management & Reset:**
  - Connect `MDC` and `MDIO` (with a `1.5 kΩ–2.2 kΩ` pull-up on `MDIO`), plus `PHY_RST_N` and `PHY_INT_N`.
  - **PTPv2 Hardware Timestamping Pin:** When using **`DP83867IR`**, route its **`SFD` (Start-of-Frame Detect)** GPIO pin directly to a `CH32H417` hardware timer input-capture pin (`TIMx_CHy`) backed by a capture DMA/FIFO. Note that `SFD` pulses on *every* frame, so firmware must correlate captures to `UDP 319` PTP event frames and calibrate RGMII TX/RX asymmetry (or substitute a native `1588v2` Gigabit PHY such as `LAN8840` / `VSC8541`; see [Analog Headroom & Clock Servo](08-analog-headroom-and-clock-servo.md)).
- **Clocking & Magnetics:**
  - Feed the PHY a `25 MHz` crystal (`±25 ppm` or better).
  - Use a `1000BASE-T` RJ45 jack with integrated magnetics (e.g., Pulse `J00-0065NL` or Würth `7499111446`) with `75 Ω` Bob Smith termination and `1000 pF / 2 kV` chassis ground decoupling.

---

## 2. Clock Tree Discipline (`PTPv2` → `24.576 MHz` Audio Clock)

AES67 requires every node on the network to share a common `PTPv2` (`IEEE 1588-2008`) wall-clock so `48 kHz` audio clocks remain sample-locked:

1. **PHY `125 MHz` / Timer Reference:** Run a `CH32H417` 32-bit general-purpose timer (`GPTM`) at `100–200 MHz` (latched via `SFD` input-capture) as the local `PTPv2` hardware timestamp counter.
2. **Audio Clock Locking (`VCXO + DAC` Primary / `CS2100-CP` Fallback):**
   - **When Unit A is PTP Master:** The `24.576 MHz` VCXO (at nominal center control voltage, or `CS2100-CP` fallback) generates `MCLK_MASTER` → `CDCLVC1108` fanout → DSPs, ADCs, and DACs. `CH32H417` broadcasts `PTPv2 Sync` + `Follow_Up` messages paced by the `AUDIO_FSYNC` (`48 kHz`) interrupt so PTP time and audio sample phase stay locked.
   - **When Unit B (or Unit A) is PTP Slave:** `CH32H417` computes the master-to-slave phase/frequency offset on each `PTPv2 Sync` cycle and disciplines the `24.576 MHz` audio clock—preferably via a **`24.576 MHz` VCXO + 16-bit DAC servo** (`<0.002 ppm` resolution) or `CS2100-CP` in **`CLK_IN` pulse-train mode**, rather than coarse `~1 ppm` `I2C` ratio-register stepping (see [Analog Headroom & Clock Servo](08-analog-headroom-and-clock-servo.md)).

---

## 3. Firmware Bring-Up Pipeline (`CH32H417` `400 MHz` V5F Core)

Start from WCH's `CH32H417EVT` Ethernet example (`openwch/ch32h417` on GitHub) and bring up in four stages:

1. **Stage 1 — `1 Gbps` Link & `lwIP` Multicast:**
   - Configure the MAC for `RGMII` `1000M` full-duplex, verify MDIO PHY ID readout (`0x2000` for TI `DP83867IR` / `0x001C` for Realtek `RTL8211F`), and confirm `ping` at `1 Gbps`.
   - Enable `LWIP_IGMP = 1` in `lwipopts.h` and configure the MAC multicast hash filter so `239.69.x.x` (AES67 audio) and `239.255.255.255` (SAP) frames pass into `lwIP` without promiscuous-mode CPU overhead.
2. **Stage 2 — `PTPv2` (`UDP 319` Event / `UDP 320` General):**
   - Run a lightweight `PTPv2` state machine (`Master` / `Slave` via BMCA) on `UDP` ports `319` and `320` (multicast `224.0.1.129`), using `SFD` timer-capture timestamps to discipline the `24.576 MHz` VCXO DAC (or `CS2100-CP` `CLK_IN` fallback).
3. **Stage 3 — Zero-Copy `SAI` TDM8 ↔ `RTP` (`L24`) Packetizer:**
   - Configure `CH32H417`'s `SAI` peripheral in **TDM8 slave mode** (clocked by `RP2354 #1`'s `12.288 MHz` `AUDIO_BCLK` and `48 kHz` `AUDIO_FSYNC`) using circular DMA buffers in `DTCM` (`256 KB` zero-wait-state RAM).
   - Every `48` samples (`1.00 ms` standard AES67 `ptime`), the DMA half/full interrupt packs `8` channels × `48` samples × `3` bytes (`24-bit` big-endian `L24` PCM = `1,152` bytes payload + `12`-byte `RFC 3550` RTP header) and pushes the frame to the RGMII TX DMA descriptor.
   - For RX, incoming `RTP` packets land in a `2–4 ms` jitter ring buffer indexed by the RTP 32-bit timestamp (`48 kHz` sample counter) before DMA feeds `SAI` TX back to `RP2354 #2`.
4. **Stage 4 — `SAP` / `SDP` Stream Announcement (`239.255.255.255:9875`):**
   - Every `1–5` seconds, transmit a `SAP` packet containing the standard AES67 `SDP` text block (`m=audio 5004 RTP/AVP 96`, `a=rtpmap:96 L24/48000/8`, `a=ptime:1`, and the `PTPv2` Grandmaster ID) so Dante Controller (AES67 mode), Behringer WING, and RAVENNA receivers can discover and subscribe to streams.

---

## 4. Starter Headers

Starter configuration headers for `CH32H417` are located in `firmware/ch32h417/`:
- `aes67_config.h` — Network, multicast, `PTPv2`, `RTP L24`, `SAP/SDP`, and `SAI` TDM8 `DTCM` buffer constants.
- `lwipopts.h` — Minimal `lwIP` configuration with `LWIP_IGMP` enabled for AES67 and SAP multicast.
