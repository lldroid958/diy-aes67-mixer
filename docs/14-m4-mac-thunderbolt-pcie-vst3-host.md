# M4 Mac mini Thunderbolt PCIe VST3 Architecture & RT-Linux Comparison

*(Reference specification for `GAP-11`; see [Artix-7 Chip, Dev Board & AES67 Stack Selection](12-fpga-chip-and-board-selection.md) and [Section C — Artix-7 FPGA DSP, Crossbar & I/O Banks](../spec/sections/c-fpga-dsp-and-routing.md).)*

> [!NOTE]
> **Repo Alignment (`GAP-11`):** The reference specification below shows `PCIe Gen2 ×4` (`Bank 216`) into an Intel `JHL7440`/`JHL8440` Thunderbolt 3/4 controller. In `diy-aes67-mixer`, **Bank 35 is `3.3 V`** (codecs, `CH32H417`, `PCIE_PERST_N`), **Bank 34 (`2.5 V`)** carries all `10` `WMAS_LVDS` diff pairs (`14` pairs spare), and **PCIe Gen2 ×1** (`TX0/RX0`) is also sufficient on `Bank 216` (`32×32` @ `96 kHz` = `12.288 MB/s` per direction, `< 3%` of a single Gen2 lane) while preserving `3` GTP lanes for optional `SFP+` stacking.

---

## 1. Full System Context & Signal Chain

This architecture integrates an **Apple Silicon M4 Mac mini** (`ARM64`, `16–32 GB` unified RAM) as the floating-point VST3 co-processor inside a hybrid live audio rig consisting of a **WMAS RF Baseband FPGA** (`48 kHz` TDD/OFDM wireless mic uplink and wireless IEM downlink) and a **Xilinx Artix-7 (`XC7A100T-FGG484`)** routing/DSP FPGA running at **`96 kHz`**.

```text
[Mic / Guitar / Drum Trigger] ──► [Low-Latency ADC] ──(WMAS RF Uplink @ 48 kHz)──► [WMAS Baseband FPGA]
                                                                                          │
                                              (Multi-Lane LVDS + 48→96 kHz Sync FIR: ~0.24 ms)
                                                                                          ▼
┌──────────────────────────────────────────────────────────┐             ┌───────────────────────────────┐
│ APPLE SILICON M4 MAC MINI                                │  TB4 PCIe   │ XILINX ARTIX-7 FPGA           │
│ ┌────────────────────────────────────────────────────┐   │  Gen3 x4    │ (XC7A100T-FGG484 @ 96 kHz)    │
│ │ PCIDriverKit (.dext)                               │   │  Tunnel     │                               │
│ │ • Allocates IOBufferMemoryDescriptor DMA Ring      │◄──┼────────────►│ • GTP Bank 216 PCIe Hard IP   │
│ │ • Programs Physical DMA Bus Addrs to Artix-7 BAR0  │   │ (8-Sample   │ • Fixed↔Float32 DSP48 Engine  │
│ └─────────────────────────┬──────────────────────────┘   │  Blocks)    │ • 20-Sample BRAM Delay Line   │
│                           │ IOConnectMapMemory()         │             │   (Phase-Aligns Local Ch)     │
│                           ▼ (Zero-Copy Shared RAM)       │             │ • 4-Sample Watchdog Bypass    │
│ ┌────────────────────────────────────────────────────┐   │             └───────────────┬───────────────┘
│ │ Headless C++20 VST3 Host (Bypasses CoreAudio)      │   │                             │
│ │ • Mach Real-Time Thread (THREAD_TIME_CONSTRAINT)   │   │ (96→48 kHz Sync FIR + LVDS: ~0.24 ms)
│ │ • Native ARM64 Neural DSP, FabFilter, Soundtoys    │   │                             ▼
│ │ • Auto-Enumerated VST3 Params <── 1 Gbps UDP ◄─────┼───┼── [Hardware Control Surface]│
│ └────────────────────────────────────────────────────┘   │   [WMAS Baseband FPGA]
└──────────────────────────────────────────────────────────┘                             │
                                              (WMAS RF Downlink @ 48 kHz)                ▼
                                              [Wireless IEM Pack] ──► [Earphone]
```

| Parameter | Specification |
|---|---|
| **Primary Compute** | Apple Silicon **M4 Mac mini** (`ARM64`, `16–32 GB` Unified RAM) |
| **End-to-End Target** | `< 9.0 ms` Glass-to-Glass (`~4.15 – 5.85 ms` Guitar/Mic) |
| **PCIe Interconnect** | Thunderbolt 4 PCIe Gen3 ×4 Tunnel (`JHL7440` / `JHL8440`) → Artix-7 GTP Quad (`Bank 216`) |
| **Driver Mechanism** | `PCIDriverKit` (`.dext`) + `IOConnectMapMemory()` (Zero-Copy Shared RAM) |
| **Audio Engine** | Headless C++20 VST3 Host (Bypasses `coreaudiod`) |
| **Control Plane** | `1 Gbps` Ethernet (`OSC` / Binary TLV over `UDP`) |

---

## 2. Head-to-Head Comparison: M4 Mac mini vs. RT-Linux (`PREEMPT_RT`)

While a direct motherboard PCIe slot on `PREEMPT_RT` Linux saves `~30–60 µs` of raw wire and thread-wakeup overhead, an M4 Mac mini over Thunderbolt eliminates `Wine`/`yabridge` IPC bridging and iLok workarounds—making the Mac faster and more reliable in real-world operation whenever commercial plugins (e.g., Neural DSP, FabFilter, Soundtoys, Valhalla) are used.

### 2.1 Pure Transport & Scheduling Overhead (Two-Way Loop, 8-Sample Block @ `96 kHz`)

| Latency Component | RT-Linux (Direct PCIe) | M4 Mac mini (Thunderbolt PCIe) | Delta (Mac vs. Linux) |
|---|---|---|---|
| **1. Block Accumulation (In + Out)** | `166.67 µs` (`8 + 8` samples) | `166.67 µs` (`8 + 8` samples) | `0 µs` (Identical) |
| **2. PCIe / Thunderbolt Bridge** | `~2 – 4 µs` (Direct PCIe Gen2) | `~25 – 40 µs` (`2×` TB encapsulation) | `+23 to +36 µs` |
| **3. Thread Wakeup / Poll Jitter** | `~1 – 3 µs` (`isolcpus` spin-poll) | `~10 – 25 µs` (Mach RT policy) | `+9 to +22 µs` |
| **Total Two-Way Wire Transport** | **`~170 – 175 µs` (`~0.17 ms`)** | **`~202 – 232 µs` (`~0.22 ms`)** | **`+0.03 to +0.06 ms`** |

### 2.2 Platform & Plugin Ecosystem Trade-Offs

| Evaluation Criteria | M4 Mac mini + Thunderbolt `PCIDriverKit` | RT-Linux (`PREEMPT_RT`) + `vfio-pci` |
|---|---|---|
| **Commercial VST3s** (Neural DSP, FabFilter, Valhalla) | **100% Native ARM64 In-Process:** Runs directly inside the host's Mach RT thread; native iLok support; zero IPC bridging. | **Requires `Wine` + `yabridge`:** Adds `+0.3–1.1 ms` cross-process IPC latency, requires `Xvfb` for iLok, and risks xruns at `8` samples. |
| **Total Guitar-to-IEM Glass-to-Glass Latency** | **`~4.15 – 5.85 ms`** (including Neural DSP `2×` oversampling + WMAS RF uplink/downlink). | `~4.24 – 6.89 ms` (penalized by `Wine`/`yabridge` IPC and larger safety buffer requirements). |
| **Native Open-Source / Custom DSP Plugins** | `~0.23 – 0.25 ms` two-way loop (within `50 µs` of Linux). | `~0.19 ms` two-way loop (lowest floor for native Linux `.so` plugins). |
| **Hardware Form Factor** | Compact `12.7 × 12.7 cm` chassis + Thunderbolt-to-PCIe/M.2 adapter (or Mac Pro 2023 for internal PCIe slots). | Industrial Mini-ITX board + PCIe/M.2 riser inside `1U`/`2U` chassis. |
| **Driver & OS Setup** | Requires writing a small `PCIDriverKit` (`.dext`) + one-time Recovery Mode `csrutil disable` for personal/private rigs. | Zero custom driver code via built-in `vfio-pci` + GRUB `isolcpus` and HugePages. |

---

## 3. M4 Mac mini Hardware & Thunderbolt PCIe Interconnect

- **Compute Hardware:** Apple **M4 Mac mini** (`10`-core CPU with `4` high-IPC Performance cores, `16 GB` or `24 GB` unified LPDDR5X memory, `512 GB` SSD). The M4's wide execution engine and large L1/L2 cache execute `8`-sample floating-point SIMD graphs well within the `83.33 µs` deadline without thermal throttling.
- **Thunderbolt-to-PCIe Bridge:** Connect the Artix-7 carrier board's PCIe Gen2 lanes (`GTP Quad Bank 216`) to an Intel **`JHL7440` / `JHL8440`** Thunderbolt 3/4 controller—either via an off-the-shelf Thunderbolt-to-M.2/PCIe adapter chassis or by placing the Thunderbolt controller IC directly on the Artix-7 carrier PCB.
- **Phase Alignment Adjustment on Artix-7:** Increase the Artix-7 local/dry channel BRAM delay line from `18` samples to **`20–22` samples (`~208–229 µs` @ `96 kHz`)** to match the Thunderbolt round-trip sample count so parallel dry channels remain phase-coherent.
- **Hardware Watchdog Failover:** If the Mac host misses an `8`-sample return deadline, the Artix-7 automatically crossfades to the dry signal within **`4` samples (`~41.7 µs`)**.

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

---

## 5. End-to-End Glass-to-Glass Latency Budget (M4 Mac mini Rig)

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

## 6. Floating-Point Co-Processor Redundancy (`FUTURE` — `GAP-12`)

Although `XC7A100T-FGG484` `Bank 216` physically has `4` GTP lanes and `2` `MGTREFCLK` pairs, Artix-7 (`XC7A100T` / `XC7A200T`) contains **only `1×` integrated PCIe Gen2 Hard IP block (`PCIE_2_1`)** and cannot bifurcate to terminate two independent hosts directly. Redundancy is tracked as a future architectural decision (`GAP-12`):

- **Preferred — Active-Active `Unit A + Unit B` Pair:** Run two `XC7A100T` units, each paired with its own M4 Mac mini over `Bank 216` `PCIe Gen2 ×1` + TB4, and cross-link `Unit A ↔ Unit B` audio over `Bank 16` (`2.5 V` `LVDS_25`) or a spare `Bank 216` GTP lane (`SFP+`). Survives both host and FPGA/PSU failures with hitless failover.
- **Alternative — Single-FPGA `2:1` PCIe Mux / Switch IC:** Switch `Host A` / `Host B` into the single `Bank 216` port externally (requires PCIe link re-training on failover, bridged by the `4`-sample hardware watchdog dry crossfade).
