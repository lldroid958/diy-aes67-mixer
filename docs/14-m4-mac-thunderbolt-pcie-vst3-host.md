# M4 Mac mini / Windows PC PCIe VST3 Offload Host & RT-Linux Comparison

*(Reference specification for `GAP-11`; see [Artix-7 Chip, Dev Board & AES67 Stack Selection](12-fpga-chip-and-board-selection.md) and [Section C — Artix-7 FPGA DSP, Crossbar & I/O Banks](../spec/sections/c-fpga-dsp-and-routing.md). The filename retains `m4-mac-thunderbolt` to preserve links from frozen `fpga/golden/contracts/pcie_insert_wrapper.yaml`.)*

> [!NOTE]
> **Repo Alignment (`GAP-11`):** The reference specification below covers either an **Apple Silicon M4 Mac mini** (`PCIe Gen2 ×4` or `×1` on `Bank 216` via an Intel `JHL7440`/`JHL8440` Thunderbolt 3/4 controller) **or** a **Windows x86-64 PC offload host** (`AAEON COM-MTHC6` + COM Express Type 6 carrier board routing CPU-direct PEG 4.0 lanes to the bridge's PCIe EP1 interface). In `diy-aes67-mixer`, **Bank 35 is `3.3 V`** (codecs, `CH32H417`, `PCIE_PERST_N`), **Bank 34 (`2.5 V`)** carries all `10` `WMAS_LVDS` diff pairs (`14` pairs spare), and **PCIe Gen2 ×1** (`TX0/RX0`) is sufficient on `Bank 216` (`32×32` @ `96 kHz` = `12.288 MB/s` per direction, `< 3%` of a single Gen2 lane) while preserving `3` GTP lanes for optional `SFP+` stacking.

---

## 1. Full System Context & Signal Chain

This architecture integrates **either** an **Apple Silicon M4 Mac mini** (`ARM64`, `16–32 GB` unified RAM, over Thunderbolt 4 PCIe) **or** a **Windows x86-64 PC** (**`AAEON COM-MTHC6`** COM Express Type 6 module with Intel Core Ultra Series processors, over direct PCIe) as the floating-point VST3 co-processor inside a hybrid live audio rig consisting of a **WMAS RF Baseband FPGA** (`48 kHz` TDD/OFDM wireless mic uplink and wireless IEM downlink) and a **Xilinx Artix-7 (`XC7A100T-FGG484`)** routing/DSP FPGA running at **`96 kHz`**.

```text
[Mic / Guitar / Drum Trigger] ──► [Low-Latency ADC] ──(WMAS RF Uplink @ 48 kHz)──► [WMAS Baseband FPGA]
                                                                                          │
                                              (Multi-Lane LVDS + 48→96 kHz Sync FIR: ~0.24 ms)
                                                                                          ▼
┌──────────────────────────────────────────────────────────┐             ┌───────────────────────────────┐
│ FLOATING-POINT VST3 HOST (Mac OR Windows PC)             │  PCIe / TB4 │ XILINX ARTIX-7 FPGA           │
│ ┌────────────────────────────────────────────────────┐   │  Gen2/3     │ (XC7A100T-FGG484 @ 96 kHz)    │
│ │ Mac: PCIDriverKit (.dext) + IOBufferMemoryDesc.    │   │  Link /     │                               │
│ │ PC:  Direct PEG 4.0 PCIe EP1 (COM-MTHC6 Carrier)   │◄──┼────────────►│ • GTP Bank 216 PCIe Hard IP   │
│ │ • Zero-Copy Shared DMA Ring (8-Sample Blocks)      │   │  Tunnel     │ • Fixed↔Float32 DSP48 Engine  │
│ └─────────────────────────┬──────────────────────────┘   │             │ • 20-Sample BRAM Delay Line   │
│                           ▼ (Zero-Copy Shared RAM)       │             │   (Phase-Aligns Local Ch)     │
│ ┌────────────────────────────────────────────────────┐   │             │ • 4-Sample Watchdog Bypass    │
│ │ Headless C++20 VST3 Host                           │   │             └───────────────┬───────────────┘
│ │ • Mac: Mach RT Thread (THREAD_TIME_CONSTRAINT)     │   │                             │
│ │ • PC:  SetThreadAffinityMask P-core + FTZ/DAZ      │   │ (96→48 kHz Sync FIR + LVDS: ~0.24 ms)
│ │ • Native ARM64 / x86-64 Commercial VST3 Plugins    │   │                             ▼
│ │ • Control / Param Plane <── 1 Gbps / 2.5GbE UDP ◄──┼───┼── [Hardware Control / Mac Shell]
│ └────────────────────────────────────────────────────┘   │   [WMAS Baseband FPGA]
└──────────────────────────────────────────────────────────┘                             │
                                              (WMAS RF Downlink @ 48 kHz)                ▼
                                              [Wireless IEM Pack] ──► [Earphone]
```

| Parameter | Option A: Apple Silicon Mac | Option B: Windows x86-64 PC |
|---|---|---|
| **Primary Compute** | **M4 Mac mini** (`ARM64`, `16–32 GB` Unified RAM) | **AAEON COM-MTHC6** (Intel Core Ultra Series, Meteor Lake-H, up to Core Ultra 9 185H / 7 155H, DDR5-5600 up to `96 GB`) |
| **End-to-End Target** | `< 9.0 ms` Glass-to-Glass (`~4.15 – 5.85 ms` Guitar/Mic) | `< 9.0 ms` Glass-to-Glass (`PENDING_MEASUREMENT`) |
| **PCIe Interconnect** | Thunderbolt 4 PCIe Gen3 ×4 Tunnel (`JHL7440` / `JHL8440`) → Artix-7 GTP Quad (`Bank 216`) | Carrier-routed CPU-direct **PEG 4.0** lanes (`PEG [x8] + [x4] + [x4]`) to bridge PCIe EP1 interface + NVMe SSD |
| **Driver / RT Pinning** | `PCIDriverKit` (`.dext`) + `IOConnectMapMemory()` (Zero-Copy Shared RAM); Mach RT thread | Windows `SetThreadAffinityMask` P-core pinning; C-states, core parking & PCIe ASPM disabled |
| **Audio Engine** | Headless C++20 VST3 Host (Bypasses `coreaudiod`) | Windows x86-64 VST3 Host (FTZ/DAZ enabled, parallel `rack_id` workers; see Section 6) |
| **Control Plane** | `1 Gbps` Ethernet (`OSC` / Binary TLV over `UDP`) | Dedicated onboard **Intel I226 `2.5GbE`** (or IP-over-Thunderbolt) out-of-band Control Plane |

---

## 2. Head-to-Head Comparison: M4 Mac mini vs. Windows PC (`COM-MTHC6`) vs. RT-Linux (`PREEMPT_RT`)

While a direct motherboard PCIe slot on `PREEMPT_RT` Linux saves `~30–60 µs` of raw wire and thread-wakeup overhead compared to Thunderbolt, both an **M4 Mac mini** (over Thunderbolt) and a **Windows x86-64 PC** (`COM-MTHC6` over direct PCIe) run commercial VST3 plugins (e.g., Neural DSP, FabFilter, Soundtoys, Valhalla) natively without `Wine`/`yabridge` IPC bridging or iLok workarounds.

### 2.1 Pure Transport & Scheduling Overhead (Two-Way Loop, 8-Sample Block @ `96 kHz`)

| Latency Component | RT-Linux (Direct PCIe) | M4 Mac mini (Thunderbolt PCIe) | Windows PC (`COM-MTHC6` Direct PCIe) |
|---|---|---|---|
| **1. Block Accumulation (In + Out)** | `166.67 µs` (`8 + 8` samples) | `166.67 µs` (`8 + 8` samples) | `166.67 µs` (`8 + 8` samples) |
| **2. PCIe / Thunderbolt Bridge** | `~2 – 4 µs` (Direct PCIe Gen2) | `~25 – 40 µs` (`2×` TB encapsulation) | `PENDING_MEASUREMENT` *(direct PEG 4.0)* |
| **3. Thread Wakeup / Poll Jitter** | `~1 – 3 µs` (`isolcpus` spin-poll) | `~10 – 25 µs` (Mach RT policy) | `PENDING_MEASUREMENT` *(P-core spin-poll)* |
| **Total Two-Way Wire Transport** | **`~170 – 175 µs` (`~0.17 ms`)** | **`~202 – 232 µs` (`~0.22 ms`)** | **`PENDING_MEASUREMENT`** |

### 2.2 Platform & Plugin Ecosystem Trade-Offs

| Evaluation Criteria | M4 Mac mini + Thunderbolt `PCIDriverKit` | Windows PC (`COM-MTHC6`) + Direct PCIe | RT-Linux (`PREEMPT_RT`) + `vfio-pci` |
|---|---|---|---|
| **Commercial VST3s** (Neural DSP, FabFilter, Valhalla) | **100% Native ARM64 In-Process:** Mach RT thread; native iLok; zero IPC bridging. | **100% Native x86-64 In-Process:** P-core pinned FTZ/DAZ workers; native iLok & legacy x86-64 plugins; zero IPC bridging. | **Requires `Wine` + `yabridge`:** Adds `+0.3–1.1 ms` cross-process IPC latency, requires `Xvfb` for iLok, and risks xruns at `8` samples. |
| **Total Guitar-to-IEM Glass-to-Glass Latency** | **`~4.15 – 5.85 ms`** (incl. Neural DSP `2×` OS + WMAS RF). | `PENDING_MEASUREMENT` *(no TB encapsulation penalty)*. | `~4.24 – 6.89 ms` (penalized by `Wine`/`yabridge` IPC). |
| **Native Open-Source / Custom DSP Plugins** | `~0.23 – 0.25 ms` two-way loop (within `50 µs` of Linux). | `PENDING_MEASUREMENT`. | `~0.19 ms` two-way loop (lowest floor for native Linux `.so` plugins). |
| **Hardware Form Factor** | Compact `12.7 × 12.7 cm` chassis + TB-to-PCIe/M.2 adapter (or Mac Pro 2023). | Embedded `95 mm × 95 mm` COM Express Type 6 module on carrier PCB inside `1U`/`2U` rack (`9 V–16 V` DC). | Industrial Mini-ITX board + PCIe/M.2 riser inside `1U`/`2U` chassis. |
| **Driver & OS Setup** | Small `PCIDriverKit` (`.dext`) + one-time Recovery Mode `csrutil disable` for personal rigs. | Windows BIOS/OS tuning (`SetThreadAffinityMask`, disable C-states, core parking & PCIe ASPM). | Zero custom driver code via built-in `vfio-pci` + GRUB `isolcpus` and HugePages. |

---

## 3. Offload Host Hardware & PCIe Interconnect

### 3.1 Option A — M4 Mac mini Hardware & Thunderbolt PCIe Interconnect

- **Compute Hardware:** Apple **M4 Mac mini** (`10`-core CPU with `4` high-IPC Performance cores, `16 GB` or `24 GB` unified LPDDR5X memory, `512 GB` SSD). The M4's wide execution engine and large L1/L2 cache execute `8`-sample floating-point SIMD graphs well within the `83.33 µs` deadline without thermal throttling.
- **Thunderbolt-to-PCIe Bridge:** Connect the Artix-7 carrier board's PCIe Gen2 lanes (`GTP Quad Bank 216`) to an Intel **`JHL7440` / `JHL8440`** Thunderbolt 3/4 controller—either via an off-the-shelf Thunderbolt-to-M.2/PCIe adapter chassis or by placing the Thunderbolt controller IC directly on the Artix-7 carrier PCB.
- **Phase Alignment Adjustment on Artix-7:** Increase the Artix-7 local/dry channel BRAM delay line from `18` samples to **`20–22` samples (`~208–229 µs` @ `96 kHz`)** to match the Thunderbolt round-trip sample count so parallel dry channels remain phase-coherent.
- **Hardware Watchdog Failover:** If the Mac host misses an `8`-sample return deadline, the Artix-7 automatically crossfades to the dry signal within **`4` samples (`~41.7 µs`)**.

### 3.2 Option B — Windows Offload Host (`AAEON COM-MTHC6` + COM Express Type 6 Carrier Board)

- **Compute Module:** **AAEON COM-MTHC6** (`COM Express Type 6 Compact`, `95 mm × 95 mm`) with **Intel Core Ultra Series** processors (Meteor Lake-H, up to **Core Ultra 9 185H** / **Core Ultra 7 155H**, `28 W–45 W` TDP), dual-channel **DDR5-5600 SODIMM** up to `96 GB`, and **`9 V–16 V` DC** input.
- **PCIe & Control Plane Routing:** Carrier board routes CPU-direct **PEG 4.0** lanes (`PEG [x8] + [x4] + [x4]`) directly to the bridge's **PCIe EP1** interface and an NVMe SSD, while dedicating the onboard **Intel I226 `2.5GbE`** controller (or IP-over-Thunderbolt) to the out-of-band Control Plane.
- **Real-Time Core Pinning:** Windows `SetThreadAffinityMask` pins the real-time spin-poll thread and parallel rack workers strictly to **Performance (P) cores**, with **C-states**, **core parking**, and **PCIe ASPM** disabled in BIOS/OS power settings.

---

## 4. Zero-Copy `PCIDriverKit` & Headless VST3 Software Architecture

Rather than routing audio through macOS `coreaudiod` (which adds CoreAudio HAL buffering and clock-drift resamplers), the macOS host streams audio directly between PCIe DMA memory and the VST3 engine:

```text
[Artix-7 PCIe Master] ──(DMA Write)──► [Physical RAM: IOBufferMemoryDescriptor] ◄──(IOConnectMapMemory)── [Headless C++20 VST3 Host]
                                            │                                                                       │
                                            ├── tx_ring[16] (Cache-Line Aligned float32[32][8])                     ├── Mach RT Thread Polls seq_id
                                            └── rx_ring[16] (Cache-Line Aligned float32[32][8]) ◄───────────────────┴── Native ARM64 VST3 process()
```

### 4.1 `PCIDriverKit` Extension (`.dext`) Responsibilities
1. **PCI Matching & BAR0 Mapping:** Match the Artix-7 PCIe Vendor/Device ID via `IOPCIDevice`, enable bus mastering (`SetBusMasterEnable(true)`), and map BAR0 MMIO control registers.
2. **Contiguous DMA Buffer Allocation:** Allocate a page-aligned shared ring buffer (`SharedDmaRegion` containing `16` TX slots and `16` RX slots of `float samples[32][8]`) via `IOBufferMemoryDescriptor::Create()` with `kIOMemoryDirectionInOut`.
3. **IOMMU DMA Address Programming:** Prepare an `IODMACommand` to obtain the physical `64`-bit PCIe bus addresses of `tx_ring` and `rx_ring`, and write those addresses directly into the Artix-7's XDMA/QDMA base address registers over BAR0.
4. **Zero-Copy User-Space Export:** Implement `IOUserClient::ExternalMethod()` and `CopyClientMemoryForType()` so the C++20 VST3 host app maps the exact same physical DMA buffer into its virtual address space via `IOConnectMapMemory()`.

### 4.2 One-Time Personal Rig Security Setup (No Apple Distribution Approval Needed)
- For a private/personal live rig where the software is not distributed publicly, boot the M4 Mac mini into macOS Recovery Mode once (`Options → Utilities → Terminal`), run `csrutil disable`, reboot into macOS, and run `systemextensionsctl developer on`.
- Approve the `.dext` once in System Settings; it auto-loads across all future reboots and power cycles. Disable macOS automatic updates to keep the touring image frozen.

### 4.3 Mach Real-Time Threading & Headless VST3 Execution
- **Real-Time Audio Thread (`THREAD_TIME_CONSTRAINT_POLICY`):** Pin a dedicated C++20 thread to an M4 Performance core with `period = 83,333 ns` (`8` samples @ `96 kHz`), `computation = 50,000 ns`, and `constraint = 80,000 ns`. It spin-polls `tx_ring[next].sequence_id`, drains a lock-free SPSC parameter queue, runs native ARM64 VST3 `process()` callbacks directly on mapped DMA pointers, writes to `rx_ring[next]`, and rings the Artix-7 BAR0 doorbell.
- **Headless VST3 Auto-Mapping & Control Plane:** A background GCD queue (`DISPATCH_QUEUE_PRIORITY_HIGH`) runs the `1 Gbps` Ethernet `OSC`/TLV UDP server, enumerates `IEditController::getParameterInfo()` (filtering out `kIsHidden` / `kIsReadOnly`) to populate the hardware controller's OLEDs/encoders, forwards `/fpga/*` commands to Artix-7 BAR0 MMIO, and warms up shadow VST3 slots off-thread for zero-dropout scene switching.

### 4.4 Frozen BAR0 MMIO Register Map & XDMA Framing (`ECO-004`)

The host-visible BAR0 MMIO v1.0 register map (32-bit little-endian, 4-byte aligned, 256-byte aperture `0x00..0xFF`) and 32-bit XDMA AXI-Stream packet framing are frozen by [`ECO-004`](../eco/ECO-004-pcie-bar0-register-map.md), tracked in `params/fpga_and_latency.yaml` (`fpga.pcie_gtp_stream.bar0_mmio`), and implemented by `fpga/rtl/pcie_xdma_shim.sv` + `tools/pcie_dma_host_bridge.py`:

| Offset | Register | Access | Reset | Summary |
|---|---|---|---|---|
| `0x00` | `BAR0_CTRL` | RW / W1P | `0x0000_0000` | `[0]` `ENABLE`, `[1]` `CLR_COUNTERS` (W1P self-clearing) |
| `0x04`–`0x10` | `TX_RING_BASE_{LO,HI}` / `RX_RING_BASE_{LO,HI}` | RW | `0x0000_0000` | 64-bit physical PCIe ring base addresses |
| `0x14` | `BAR0_DOORBELL` | RW (side-effect) | `0x0000_0000` | Completed RX block seq (`[15:0]`); write with `|wstrb` pulses `doorbell_pulse` |
| `0x18` | `BAR0_WD_STATUS` | RO | `0x0000_0000` | `[1:0]` live `wd_state` (`0=WET, 1=TO_DRY, 2=DRY, 3=TO_WET`) |
| `0x1C`–`0x24` | `MISS_CNT` / `RECOV_CNT` / `DISCARD_CNT` | RO | `0x0000_0000` | 32-bit saturating watchdog/RX-discard counters |
| `0x28` | `BAR0_WD_FADE_Q` | RO | `0x0000_0000` | Live 32-bit Q2.30 fade word `wd_a_q` |
| `0x2C` | `BAR0_TX_SEQ_LAST` | RO | `0x0000_0000` | `[31]` `tx_seen`, `[15:0]` last completed TX block seq |
| `0x30` | `BAR0_GEOMETRY` | RO | `{8'(L), 8'(RING_SLOTS), 8'(B), 8'(N_CH)}` | `0x1410_0820` at default `L=20, RING_SLOTS=16, B=8, N_CH=32` |
| `0x34` | `BAR0_ABI_VERSION` | RO | `0x4136_0100` | Magic `"A6"` + v1.0 |
| `0x38` | `BAR0_SHIM_ERR_CNT` | RO | `0x0000_0000` | `[31:16]` saturating C2H drop count, `[15:0]` saturating H2C error count |

- **AXI4-Lite Errors:** Writes to RO (`0x18..0x38`) or unmapped/misaligned offsets return `SLVERR` (`2'b10`) without side effects; reads from unmapped/misaligned offsets return `SLVERR` and `0`.
- **XDMA AXI-Stream Framing (`FRAME_MAGIC = 0xA601`):** Word `0` is `{16'hA601, seq[15:0]}` (`tlast=0`); words `1..N_CH*B` are channel-major `ch*B + smp` 24-in-32 words (`[31:8]` = Q1.23, C2H `[7:0]=0`, H2C `[0]=dma_rx_sat`, `[7:1]=0`) with `tlast=1` on the final word.
- **Audio Backpressure Safety:** `pcie_xdma_shim` drives `dma_tx_ready = ~rst` unconditionally so a stalled/disabled host never stalls `pcie_insert_wrapper.sv`.

---

## 5. End-to-End Glass-to-Glass Latency Budget (M4 Mac mini Rig)

*(Reference budget below is for the M4 Mac mini Thunderbolt 4 path. For the Windows `COM-MTHC6` direct PEG 4.0 path, stage 4 transport latency is `PENDING_MEASUREMENT`.)*

| Signal Chain Stage | Transport / Mechanism | Added Latency | Running Total | Target Status |
|---|---|---|---|---|
| **1. Guitar / Mic → ADC** | TX Pack Minimal-Phase ADC | `0.25 – 0.50 ms` | `0.50 ms` | Within budget |
| **2. TX Codec + WMAS RF Uplink** | `48 kHz` TDD/OFDM Air Link | `1.00 – 1.50 ms` | `2.00 ms` | Within budget |
| **3. WMAS FPGA → Artix-7** | LVDS + `48→96 kHz` Sync FIR | `0.24 ms` | `2.24 ms` | Phase-locked |
| **4. Artix-7 ↔ M4 Mac mini** | TB4 PCIe DMA (`8`-Sample) | `0.22 ms` | `2.46 ms` | Zero-copy DMA |
| **5. Native ARM64 Neural DSP** | In-Process VST3 (`2×` OS) | `0.65 – 0.95 ms` | `3.41 ms` | `0 ms` for zero-LA FX |
| **6. Artix-7 Sum → WMAS FPGA** | Matrix + `96→48 kHz` FIR + LVDS | `0.26 ms` | `3.67 ms` | `20`-smp delay aligned |
| **7. WMAS RF Downlink + IEM DAC** | `48 kHz` TDD/OFDM + RX DAC | `1.25 – 2.00 ms` | **`5.67 ms`** | **`> 3.3 ms` headroom** |

---

## 6. Windows x86-64 VST3 Host

### 6.1 Threading Model

- **Real-Time Audio Thread(s):** Pinned core(s), pre-allocated buffers, FTZ/DAZ enabled (`_MM_SET_FLUSH_ZERO_MODE(_MM_FLUSH_ZERO_ON)` and `_MM_SET_DENORMALS_ZERO_MODE(_MM_DENORMALS_ZERO_ON)`) to prevent subnormal CPU spikes during reverb/compressor decays. Independent `rack_id` slices execute in parallel when multiple racks are active.
- **Control & Plugin Lifecycle Thread:** Handles dynamic library loading, `IHostApplication` / `IComponentHandler` setup, `setupProcessing()`, `setActive(true)`, `setProcessing(true)`, and `IBStream` state recall before publishing the prepared chain pointer atomically to the real-time thread. Aggregates updated `getLatencySamples()` once per committed chain revision before sending a single latency update message to the Mac shell.
- **UI Thread:** Hosts optional remote plugin editors and parameter enumeration queries.

### 6.2 Remote Plugin UI Strategies

- **Auto-Generated Parameter UI:** Query `IEditController::getParameterInfo()` (`title`, `units`, `stepCount`, `defaultNormalizedValue`) on the PC and render native controls inside the Mac rack UI. Zero frame-capture overhead.
- **Offscreen `IPlugView` Capture:** Instantiate the native VST3 editor inside a hidden Win32 window on the PC UI thread, capture dirty regions via Direct3D texture readback or Desktop Duplication, encode over the control plane, and forward pointer/keyboard input back.
- **Direct PC Display:** Display native `IPlugView` windows on a monitor attached directly to the Windows PC GPU while keeping parameter automation synchronized with the Mac shell.

---

## 7. Floating-Point Co-Processor Redundancy (`FUTURE` — `GAP-12`)

Although `XC7A100T-FGG484` `Bank 216` physically has `4` GTP lanes and `2` `MGTREFCLK` pairs, Artix-7 (`XC7A100T` / `XC7A200T`) contains **only `1×` integrated PCIe Gen2 Hard IP block (`PCIE_2_1`)** and cannot bifurcate to terminate two independent hosts directly. Redundancy is tracked as a future architectural decision (`GAP-12`):

- **Preferred — Active-Active `Unit A + Unit B` Pair:** Run two `XC7A100T` units, each paired with its own offload host (M4 Mac mini over `Bank 216` `PCIe Gen2 ×1` + TB4, or Windows `COM-MTHC6` PC over direct PCIe), and cross-link `Unit A ↔ Unit B` audio over `Bank 16` (`2.5 V` `LVDS_25`) or a spare `Bank 216` GTP lane (`SFP+`). Survives both host and FPGA/PSU failures with hitless failover.
- **Alternative — Single-FPGA `2:1` PCIe Mux / Switch IC:** Switch `Host A` / `Host B` into the single `Bank 216` port externally (requires PCIe link re-training on failover, bridged by the `4`-sample hardware watchdog dry crossfade).
