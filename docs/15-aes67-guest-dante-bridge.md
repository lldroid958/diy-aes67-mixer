# 15 — External Air-Gapped 4-Channel AES67 ↔ Guest Dante Bridge

> **Status:** `PENDING_DECISION` (companion hardware design — does not modify locked mainboard `params/*.yaml` or Artix-7 `ST 2022-7` dual-RJ45 allocation in `ECO-001`)

This document defines an **external, DIY, physically air-gapped 4-channel audio bridge** (Option 1) that connects the house **AES67** network (`diy-aes67-mixer`) to a guest's **Dante** network (operating in AES67 mode) while guaranteeing **mutual network invisibility**:

- The guest Dante network sees **only** a single 4-channel AES67 endpoint (`L24/48000/4`).
- The house AES67 network sees **only** a single 4-channel AES67 endpoint (`L24/48000/4`).
- **Zero Ethernet frames** cross between the two networks—no ARP, DHCP, `mDNS`, `SAP/SDP`, `PTPv2`, Dante control/discovery, or `UDP 0xDFAC` stacking traffic.

---

## 1. Why an Air-Gapped Audio Bridge (Not a Switch, VLAN, or Router)

Both AES67 and Dante rely on shared L2/L3 multicast and tight clock coordination:

| Protocol / Traffic | Address / Port | Risk if Bridged or Routed |
|---|---|---|
| `PTPv2` (`IEEE 1588-2008`) | `224.0.1.129` (`UDP 319`, `320`) | Guest Dante Leader / GM can hijack house `24.576 MHz` VCXO clock (or vice versa) |
| `SAP/SDP` discovery | `239.255.255.255:9875` | Exposes stream names, channel counts, IPs, and GM IDs across networks |
| `mDNS` / Dante discovery | `224.0.0.251:5353` + Dante UDP | Exposes device hostnames, firmware versions, and patch surfaces |
| Unicast/multicast RTP & control | `239.69.x.x:5004`, `UDP 0xDFAC` | Leaks unrelated audio streams or console control plane |

Using two completely separate Ethernet/AES67 stacks connected **only by raw PCM audio through an Asynchronous Sample Rate Converter (ASRC)** makes network leakage physically impossible rather than dependent on ACL/firewall rules.

---

## 2. System Architecture

```mermaid
flowchart LR
    subgraph HOUSE["House AES67 Network"]
        MIXER["diy-aes67-mixer<br/>(House PTPv2 GM)"]
    end

    subgraph BRIDGE["External Guest Bridge (No Packet Path)"]
        direction LR
        NODE_A["Side A Node<br/>(MAC/PHY A + AES67 + PTPv2)"]
        ASRC["4-ch Bidirectional ASRC<br/>(TDM4 / I2S, PCM Only)"]
        NODE_B["Side B Node<br/>(MAC/PHY B + AES67 + PTPv2)"]
        NODE_A <-->|"4 ch PCM<br/>(House Clock)"| ASRC
        ASRC <-->|"4 ch PCM<br/>(Guest Clock)"| NODE_B
    end

    subgraph GUEST["Guest Dante Network (AES67 Mode)"]
        DANTE["Guest Dante Devices<br/>(Guest PTPv2 GM / Leader)"]
    end

    MIXER <-->|"RJ45 #1<br/>House Subnet"| NODE_A
    NODE_B <-->|"RJ45 #2<br/>Guest Subnet"| DANTE
```

### Key Design Properties
- **No shared L2/L3 fabric:** Side A and Side B have separate RJ45 jacks with integrated magnetics, separate MAC/PHY pairs, separate IP stacks, and separate `PTPv2` state machines.
- **No shared audio clock domain:** Side A locks to the house `PTPv2` domain; Side B locks to the guest `PTPv2` domain. The two clock domains meet **only** inside the 4-ch ASRC.
- **Main mixer unaffected:** Both Artix-7 RGMII PHYs on `diy-aes67-mixer` (Banks `14`/`15`) remain available for `ST 2022-7` redundancy and multi-unit stacking (`ECO-001`).

---

## 3. Hardware Implementation Options (Inside the Bridge Box)

Two practical DIY builds meet the exact same isolation contract:

1. **Dual-Node MCU/SoM + Hardware ASRC**
   - Two identical Ethernet + AES67 nodes (Side A & Side B), each with its own `100M` or `1G` MAC/PHY and hardware `1588v2` timestamping capability.
   - Interconnected across the isolation barrier **solely** via `I2S` / `TDM4` lines routed through a hardware 4-ch ASRC (e.g., `2× TI SRC4192` or `SRC4392` for bidirectional `4×4` audio).
   - Easiest to reason about physically: there is no shared CPU memory, no shared DMA bus, and no shared Ethernet switch fabric.
2. **Single Small FPGA (Two Independent MACs + Soft/Hard ASRC)**
   - Two completely independent `verilog-ethernet` + AES67 + `PTPv2` instances on separate RGMII PHYs, with **zero** crossbar or FIFO paths for Ethernet frames.
   - Only 4-channel PCM sample streams cross between the two clock domains through an FPGA ASRC core.
   - More compact single-chip BOM, but requires a static review/simulation check confirming zero inter-domain packet coupling.

> **Power & Grounding Note:** Keep Ethernet magnetics chassis-isolated per standard `1000BASE-T` practice (`75 Ω` Bob Smith termination, `1000 pF / 2 kV` chassis decoupling). Audio-only digital isolation (`I2S`/`TDM4` across `ISO774x`-class isolators) can be added if ground-loop isolation between house and guest racks is desired.

---

## 4. Clocking & ASRC Rules

Because house and guest networks run independent `PTPv2` Grandmasters, **ASRC is mandatory**:

- **Without ASRC:** Any ppm mismatch between house and guest clocks causes periodic buffer underruns/overruns (clicks, pops, or muting).
- **With ASRC:**
  - House side can run at `48 kHz` **or** `96 kHz` (matching `diy-aes67-mixer` operating rate).
  - Guest side always presents **`48 kHz`** (`L24`, `1 ms` `ptime`), matching Dante's AES67 mode requirement.
  - Directionality is flexible: `4×0` (one-way house → guest broadcast/press feed) needs only 4 ASRC channels; `4×4` (bidirectional talkback/stem exchange) needs 8 ASRC channels total (`2×` 4-ch stereo/quad pairs).
- **Default PTPv2 Role (Side B / Guest):**
  - **`Slave-only` (`slaveOnly = true`)** by default so the bridge **never** becomes Grandmaster or disrupts the guest's Dante Leader.
  - Optional manual toggle to act as GM **only** for standalone bench testing or a clockless isolated guest switch.

---

## 5. Guest-Side AES67 / Dante Compatibility Checklist

Configure **Side B** with these defaults for plug-and-play interoperability with Dante Controller in AES67 mode:

| Parameter | Default Value | Notes |
|---|---|---|
| Audio Encoding | `L24` (`24`-bit big-endian PCM) | Standard AES67 |
| Sample Rate | `48000 Hz` | Required by Dante AES67 mode (ASRC decouples from house `96 kHz`) |
| Channel Count | `4` | Only the 4 patched bridge channels |
| Packet Time (`ptime`) | `1 ms` (`48` samples/pkt) | Standard AES67 / Dante interop |
| Multicast RTP Range | `239.69.x.x` (`UDP 5004`) | User-configurable to avoid colliding with guest streams |
| Discovery | `SAP/SDP` (`239.255.255.255:9875`) | Must advertise the **guest** `PTPv2` GM ID, never the house GM ID |
| `PTPv2` Domain | `0` (configurable `0–127`) | Must match guest AES67 `PTPv2` domain |
| `PTPv2` Role | `Slave-only` | Prevents hijacking guest Dante Leader |
| IP Addressing | DHCP with Link-Local fallback (`169.254.x.x`) | Or static IP per guest production sheet |

### Explicitly Never Crossed Between Side A and Side B
- `ARP`, `ICMP`, `DHCP`, `IGMP`
- `mDNS` (`224.0.0.251:5353`) and Dante discovery/control ports
- `SAP/SDP` (`239.255.255.255:9875`)
- `PTPv2` (`224.0.1.129`, `UDP 319/320`)
- `UDP 0xDFAC` stacking protocol and `CH32H417` control plane
- Any RTP stream other than the 4 patched bridge channels

---

## 6. Latency & Verification Plan (`PENDING_MEASUREMENT`)

No hardware measurements have been recorded yet. Track verification before live deployment:

1. **Isolation Test (Mandatory):**
   - Capture traffic on Side B while running full `diy-aes67-mixer` discovery, `SAP/SDP`, `PTPv2`, `UDP 0xDFAC`, and unrelated AES67 streams on Side A.
   - Pass criteria: **0** house IPs, GM IDs, stream names, or control frames appear on Side B (and vice versa).
2. **Dante Interop Test:**
   - Subscribe a Dante device in AES67 mode to the 4-channel stream advertised by Side B; confirm clean lock with zero dropped packets over a `≥ 1 hour` soak.
3. **Clock-Drift / ASRC Stress Test:**
   - Run house `PTPv2` GM at `+50 ppm` and guest `PTPv2` GM at `-50 ppm` (`100 ppm` differential).
   - Pass criteria: **0** clicks, pops, or buffer slip events over `≥ 1 hour` continuous audio.
4. **Latency Measurement (`PENDING_MEASUREMENT`):**
   - Record one-way Side A wire-in → Side B wire-out latency (expected dominated by two `1 ms` AES67 packet times + RX jitter buffers + ASRC group delay; measure directly on bench and store under `reports/`).
5. **Failure-Mode Test:**
   - Unplug Side B Ethernet: house mixer continues uninterrupted with zero glitches on non-bridge buses.
   - Power-cycle Side B: Side A stays locked to house GM; bridge re-acquires guest lock silently without broadcasting GM announcements.

---

## 7. Open Decisions Before Schematic Capture

- **Directionality:** `4×0` (send-only) vs. `4×4` (bidirectional).
- **Hardware Platform:** Dual-node MCU/SoM + hardware ASRC (`SRC4192`/`SRC4392`) vs. single small FPGA with two isolated MAC/AES67 instances.
- **Control UI:** Local dip-switch/OLED config for guest IP, multicast address, and `PTPv2` domain (so no management port ever needs to bridge into either network).
- **Galvanic Audio Isolation:** Optional `ISO774x` digital isolators across the `TDM4`/`I2S` boundary between Side A and Side B.
