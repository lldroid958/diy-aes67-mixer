# RT-Linux PCIe VST3 Co-Processor & Hybrid Live Audio Architecture

*(Reference specification for `GAP-11`; see [Artix-7 Chip, Dev Board & AES67 Stack Selection](12-fpga-chip-and-board-selection.md) and [Section C — Artix-7 FPGA DSP, Crossbar & I/O Banks](../spec/sections/c-fpga-dsp-and-routing.md).)*

> [!NOTE]
> **Repo Alignment (`GAP-11`):** The reference specification below shows `PCIe Gen2 ×4` (`Bank 216`) and `WMAS_LVDS` on `Bank 34 & 35 (2.5 V)`. In `diy-aes67-mixer`, **Bank 35 is `3.3 V`** (codecs, `CH32H417`, `PCIE_PERST_N`), **Bank 34 (`2.5 V`)** carries all `10` `WMAS_LVDS` diff pairs (`14` pairs spare), and **PCIe Gen2 ×1** (`TX0/RX0`) is recommended on `Bank 216` to preserve `3` GTP lanes for optional `SFP+` stacking (`32×32` @ `96 kHz` requires `12.288 MB/s` per direction, `< 3%` of a single Gen2 lane).

---

## 1. System Overview & Signal Topology

This architecture pairs a deterministic fixed-point **Xilinx Artix-7 (`XC7A100T-FGG484`)** audio routing/DSP core (`96 kHz`) with a headless **Real-Time Linux (`PREEMPT_RT`) `x86_64`** floating-point VST3 co-processor over **PCIe Gen2**, bridged to a **WMAS RF Baseband FPGA** over synchronous multi-lane **LVDS**.

```text
[Mic Capsule] ──► [Low-Latency SAR / Minimal-Phase ADC @ 48 kHz]
                        │
                        ▼ (WMAS TDD/OFDM RF Uplink: ~1.0–1.5 ms)
                 [WMAS Baseband FPGA]
                        │
                        ▼ (Multi-Lane Synchronous LVDS + 48→96 kHz Sync FIR: ~0.24 ms)
┌────────────────────────────────────────────────────────────────────────┐
│ XILINX ARTIX-7 FPGA (XC7A100T-FGG484)                                  │
│ • Fixed-Point Channel Strips, Crosspoint Matrix & IEM Mixers           │
│ • Insert Send/Return Pool ◄══(PCIe Gen2, 8-Sample DMA)══► [RT-Linux VST3 Host]
│ • BRAM Delay Line (18 samples @ 96 kHz) aligns dry/local ch            │
│ • Hardware Watchdog Auto-Bypass (4-sample dry crossfade)               │
└───────────────────────────────────┬────────────────────────────────────┘
                                    │                         ▲ (OSC/TLV over UDP)
                        ┌───────────┘                         │
                        ▼ (96→48 kHz Sync FIR + LVDS: ~0.24 ms)  [Hardware Control Surface]
                 [WMAS Baseband FPGA]
                        │
                        ▼ (WMAS TDD/OFDM RF Downlink: ~1.0–1.5 ms)
                 [Wireless IEM Bodypack] ──► [Minimal-Phase DAC @ 48 kHz] ──► [Earphone Jack]
```

| Parameter | Specification |
|---|---|
| **End-to-End Target** | `< 9.0 ms` Glass-to-Glass (`~4.69 ms` nominal) |
| **Core Routing FPGA** | Xilinx Artix-7 (`XC7A100T-FGG484`) @ `96 kHz` |
| **RF Baseband Link** | WMAS TDD/OFDM @ `48 kHz` + Multi-Lane `LVDS_25` (`24.576 Mbps`/lane × `4` lanes = `98.304 Mbps`) |
| **VST3 Co-Processor** | Headless `PREEMPT_RT` `x86_64` via PCIe Gen2 (`×1` or `×4`, `5.0 GT/s`, Artix-7 GTP `Bank 216`) |
| **Audio Driver Layer** | Zero-Driver User-Space (`vfio-pci` + `2 MB` Static HugePages) |
| **Two-Way PCIe Loop Latency** | `~187 µs` (`0.19 ms`, `18` samples @ `96 kHz` for `8`-sample DMA block) |
| **Control Plane** | `1 Gbps` Ethernet (`OSC` / Binary TLV over `UDP`, Port `9000` RX / `9001` TX) |

---

## 2. End-to-End Glass-to-Glass Latency Budget (`< 9.0 ms`)

Running the Artix-7 core and PCIe DMA loop at **`96 kHz` (`10.42 µs/sample`)** with **`8`-sample DMA blocks** confines the entire wired digital loop (including two-way PCIe VST3 round-trip and sample-rate conversion filters) to **`~0.69 ms`**, leaving `> 4.3 ms` of safety headroom beneath the `9.0 ms` ceiling.

| Signal Chain Stage | Domain / Transport | Added Latency | Running Total | Critical Engineering Constraint |
|---|---|---|---|---|
| **1. Mic Capsule → ADC** | Wireless TX Pack (`48 kHz`) | `0.25 – 0.50 ms` | `0.50 ms` | Use SAR or minimal-phase Delta-Sigma ADC; avoid linear-phase decimation filters (`~1.0 ms` penalty). |
| **2. TX Codec + RF Uplink** | WMAS TDD/OFDM Air Link | `1.00 – 1.50 ms` | `2.00 ms` | Low-latency sub-band/ADPCM coding + TDD slot framing + RF demodulation. |
| **3. WMAS FPGA → Artix-7** | LVDS + `48→96 kHz` FIR | `0.24 ms` | `2.24 ms` | `1–2` samples LVDS (`~15 µs`) + `47`-tap sync half-band FIR (`23` samples @ `96 kHz` = `239.6 µs`). |
| **4. Artix-7 ↔ RT-Linux VST3** | PCIe Gen2 DMA (`8`-Sample) | `0.19 ms` | `2.43 ms` | **Two-way:** `8` samples in (`83.3 µs`) + `~20 µs` VST3/DMA + `8` samples out (`83.3 µs`). Zero-lookahead VST3s only. |
| **5. Artix-7 Summing Matrix** | Fixed-Point DSP + BRAM | `0.02 ms` | `2.45 ms` | Local/dry Artix-7 channels delayed by `18` samples (`~187.5 µs`) to phase-align with returning PCIe audio. |
| **6. Artix-7 → WMAS FPGA** | `96→48 kHz` FIR + LVDS | `0.24 ms` | `2.69 ms` | `47`-tap sync half-band FIR (`~239.6 µs`) + `1–2` samples LVDS (`~15 µs`). |
| **7. RX Codec + RF Downlink** | WMAS TDD/OFDM Air Link | `1.00 – 1.50 ms` | `4.19 ms` | Downlink air-frame scheduling + IEM receiver demodulation & decoding. |
| **8. IEM DAC → Earphone** | Wireless RX Pack (`48 kHz`) | `0.25 – 0.50 ms` | `4.69 ms` | Minimal-phase DAC reconstruction filter + analog headphone driver. |

---

## 3. Artix-7 (`XC7A100T-FGG484`) PCIe & LVDS Hardware Rules

Never route PCIe over standard HR/HP I/O banks; use the dedicated **GTP Quad (`Bank 216`)**. Keep the host motherboard physically separate from the Artix-7 carrier PCB via an **M.2 Key M (`2280`)** adapter, **PCIe edge connector**, or **OCuLink** cable (`15 cm` max = `~1 ns` propagation delay) to isolate DDR5/VRM noise from audio/RF clocks.

| Net / Interface | Artix-7 Pin / Bank (`FGG484`) | Standard | Hardware & Layout Rules |
|---|---|---|---|
| `PCIE_REFCLK_P / N` | `F6 / E6` (`MGTREFCLK0_216`) | `HCSL` (`100 MHz`) | From Linux PCIe slot; route `85 Ω` diff with zero stubs. |
| `PCIE_TX[0..3]_P / N` | `B4/A4`, `D5/C5`, `F4/E4`, `H4/G4` (`TX0` for `×1`) | `CML` (`5.0 GT/s`) | Place `100 nF` (`0402`) AC-coupling caps near connector; `85 Ω` diff. |
| `PCIE_RX[0..3]_P / N` | `B8/A8`, `D9/C9`, `F8/E8`, `H8/G8` (`RX0` for `×1`) | `CML` (`5.0 GT/s`) | Host-side AC coupled; intra-pair skew `< 5 mils` (`0.127 mm`). |
| `PCIE_PERST_N` | `Bank 35` (`3.3 V` HR pin) | `LVCMOS33` | Active-low PCIe reset from host; drives `sys_rst_n` of PCIe hard block. |
| `WMAS_LVDS_TX/RX` | `Bank 34` (`VCCO = 2.5 V`) | `LVDS_25` | Source-synchronous bit clock, frame sync, and `4` TX / `4` RX data pairs (`24.576 Mbps`/lane). |
| `MGTAVCC` / `MGTAVTT` | Dedicated GTP Power Pins | `1.0 V` / `1.2 V` | Isolated ultra-low-noise LDOs + ferrite beads, separate from digital core. |

*(Verify exact `FGG484` pin coordinates against Xilinx UG475 before locking PCB footprint.)*

### Deterministic FPGA Insert Matrix & Failover Logic
1. **Bidirectional Bus Mastering (XDMA/QDMA):** The Artix-7 initiates *both* DMA writes (to Linux RAM) and DMA reads (from Linux RAM) directly from its hardware `96 kHz` sample counter, eliminating OS timer jitter.
2. **Hardware Fixed-to-Float Conversion:** DSP48 slices convert `24`-bit fixed-point audio to IEEE-754 `float32` prior to PCIe TX DMA and back to `24`-bit fixed-point upon PCIe RX DMA, allowing Linux VST3 plugins to read/write DMA buffers with zero format conversion.
3. **BRAM Delay Compensation & Watchdog Bypass:** Local/dry Artix-7 channels pass through an **`18`-sample BRAM delay line (`187.5 µs` @ `96 kHz`)** before summing with PCIe returns to prevent comb filtering. If Linux misses a single `8`-sample deadline, a hardware watchdog crossfades the insert to dry bypass within **`4` samples (`~41.7 µs`)**.

---

## 4. RT-Linux Co-Processor Hardware, Kernel & Zero-Driver DMA

### 4.1 Linux Host Hardware BOM
- **CPU:** **AMD Ryzen 7 8700G / 7700 (`65 W`)** or **Intel Core i7-14700T / Ultra 7 265T (`35–65 W`)** (`x86_64` mandatory for native Linux VST3 binaries and AVX2/AVX-512 SIMD; large L2/L3 cache keeps `8`-sample working sets in cache).
- **Motherboard:** Industrial **Mini-ITX** (e.g., ASRock Industrial `IMB-X1314` / `IMB-A1002` or ASUS `Pro H610T`) with PCIe `×4`/`×16` or `M.2 Key M` (`PCIe Gen4 ×4`) plus Intel `I210` / `I226-V` `1 Gbps` NIC(s).
- **RAM & HugePages:** **`32 GB` DDR5 (`2 × 16 GB`)** at JEDEC speed (`4800/5200 MT/s`, XMP/EXPO disabled); **`1 GB` static HugePages (`512 × 2 MB`)** for contiguous, non-swappable DMA ring buffers.
- **Storage & Cooling:** **`512 GB` Industrial NVMe SSD** (boot into RAM; `overlayroot` read-only root during live shows) + all-copper low-profile active cooler (fan PWM fixed at `70%` in BIOS) + `250 W` industrial DC-ATX PSU.

### 4.2 BIOS & `PREEMPT_RT` Kernel Setup
- **BIOS/UEFI:** Disable all CPU C-states (`C1E`, `C6`, Package C-State), disable Turbo Boost / dynamic frequency scaling (lock base/all-core clock), disable SMT / Hyper-Threading, and enable `VT-d` / `AMD-Vi` (IOMMU).
- **OS & Kernel:** Minimal headless Debian 12 / Ubuntu 24.04 LTS Server with `linux-image-rt-amd64` and `/etc/default/grub`:
  ```text
  GRUB_CMDLINE_LINUX_DEFAULT="quiet isolcpus=1,2,3 nohz_full=1,2,3 rcu_nocbs=1,2,3 processor.max_cstate=0 intel_idle.max_cstate=0 nosmt default_hugepagesz=2M hugepagesz=2M hugepages=512 iommu=pt vfio-pci.ids=10ee:7024"
  ```
  - `vfio-pci.ids=10ee:7024` binds the Artix-7 directly to `vfio-pci` at boot so the user-space C++20 daemon can `mmap()` BAR0 registers and HugePage DMA buffers without a custom kernel driver.

### 4.3 Cache-Line Aligned HugePage DMA Ring & Core Pinning
```cpp
struct alignas(64) AudioDmaBlock {
    uint64_t sequence_id;         // Incremented every 8 samples by Artix-7 (TX) / Host (RX)
    uint32_t active_channel_mask; // Bitmask of active channels (up to 32)
    uint32_t status_flags;        // Underrun / watchdog flags
    float    samples[32][8];      // Non-interleaved float32 (ready for VST3 process())
};

struct alignas(4096) SharedDmaRegion {
    AudioDmaBlock tx_ring[16];    // FPGA -> Linux (16 slots = 128 samples ring depth)
    AudioDmaBlock rx_ring[16];    // Linux -> FPGA (16 slots = 128 samples ring depth)
};
```

| CPU Core | Scheduler Policy | Assigned Responsibilities |
|---|---|---|
| **Core 0** | `SCHED_OTHER` (OS Default) | Linux kernel housekeeping, SSH diagnostics, systemd journal, network IRQ handling. |
| **Core 1** | `SCHED_FIFO` (Priority `99`) | **Real-Time Audio Engine:** Spin-polls `tx_ring[next].sequence_id` via `_mm_pause()`, drains SPSC parameter queue, runs headless VST3 `process()`, writes `rx_ring[next]`, rings BAR0 doorbell. Zero syscalls/locks/allocations. |
| **Core 2** | `SCHED_FIFO` (Priority `80`) | **Control & Network Thread:** `1 Gbps` UDP sockets (`OSC`/TLV), updates VST3 `IEditController`, forwards `/fpga/*` writes to Artix-7 BAR0 MMIO, pushes parameter events to Core 1 via SPSC ring buffer. |
| **Core 3** | `SCHED_OTHER` (Isolated) | **Background Loader & Staging:** Loads `.vst3` shared objects (`dlopen()`), warms up shadow slots (`64` silent blocks), and executes atomic slot pointer swaps on Core 1 with a `16`-sample equal-power crossfade. |

---

## 5. Headless VST3 Hosting & Unified Ethernet Control

### 5.1 Direct VST3 C++ SDK Hosting
- Instantiate `IComponent` and `IEditController` directly from `IPluginFactory` (`pluginterfaces/vst/`, bypassing JUCE/GUI overhead) with `kRealtime`, `kSample32`, `maxSamplesPerBlock = 8`, and `sampleRate = 96000.0`.
- Inspect `IAudioProcessor::getLatencySamples()`; reject or bypass any plugin/mode with `> 0` lookahead samples during live operation.
- **Soft-Gated vs. Hard-Gated Auto-Mapping:** Standard plugins expose parameters via `getParameterInfo()` (stripped of `kIsHidden`/`kIsReadOnly`, grouped by `unitId`, and sent as a JSON/TLV manifest to the hardware controller). Hard-gated engines (e.g., Kontakt, Omnisphere, Reaktor, Guitar Rig) map to a standardized **16-Slot Host Automation Contract** (`#000–#015`).

### 5.2 Unified Gigabit Ethernet Control Protocol (`OSC`/TLV over `UDP`, `9000` RX / `9001` TX)
| Address Pattern | Target Domain | Execution Path & Latency |
|---|---|---|
| `/fpga/ch/{1..64}/eq/...`<br>`/fpga/matrix/{in}/{out}` | Artix-7 DSP | Core 2 translates address to `32`-bit AXI-Lite offset and writes directly to Artix-7 BAR0 MMIO over PCIe (`< 5 µs`). |
| `/vst/slot/{1..16}/param/{id}` | RT-Linux VST3 | Core 2 updates `IEditController` and pushes normalized `double` to Core 1 SPSC queue; applied at next `8`-sample boundary (`< 85 µs`). |
| `/vst/slot/{1..16}/load` | RT-Linux Loader | Core 3 loads `.vst3` off-thread, enumerates parameter tree, and pushes `/ctrl/manifest/{slot}` to hardware controller. |
| `/scene/recall/{scene_id}` | Unified System | Pre-staged Artix-7 register burst + shadow VST3 slot pointer swap triggered synchronously on a single `8`-sample frame boundary. |

---

## 6. Linux Host Bring-Up & Verification Checklist
1. **Verify PCIe Link Training:** `lspci -vvv -d 10ee:7024` confirms `LnkSta: Speed 5GT/s (ok)`, `Width x1` (or `x4`) `(ok)`, and `Kernel driver in use: vfio-pci`.
2. **Verify HugePage Allocation:** `cat /proc/meminfo | grep HugePages` confirms `HugePages_Total: 512` and `HugePages_Free: 512` before starting the host daemon.
3. **Measure Worst-Case Core Jitter:** `cyclictest -m -Sp99 -i100 -d60s -a1` on isolated Core 1 stays strictly `< 10 µs` (within the `83.33 µs` block budget).
4. **Verify Phase Alignment on Artix-7:** Inject a `1 kHz` impulse into both a dry Artix-7 channel and a bypassed PCIe VST3 insert loop; confirm zero comb filtering at the summing bus (`18`-sample BRAM delay compensation).
