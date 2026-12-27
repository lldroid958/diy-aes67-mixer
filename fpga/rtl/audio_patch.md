# Console frame patch

The Vivado console flow sets PATCH_ENABLE=1. The module default of zero keeps
standalone transport ports available for existing integrations. With patching
enabled the top owns PCIe and LVDS receive readiness and external TX inputs
are inactive (their ready outputs stay low). All audio interfaces at this
boundary share clk. Do not drive selectors asynchronously.

Each selector occupies one byte, destination zero in the least significant
byte. Invalid selections, including 0xff, produce silence. Repeated source
indices fan out. The controller must hold a complete map stable across the
acceptance edge. There is no cross-frame scene barrier across pipeline stages.

| Selector | Destinations | Source indices in ascending order | Sampled on |
| --- | --- | --- | --- |
| patch_strip | Console strips | Local TDM slots, AES67 RX, PCIe insert returns, LVDS RX concatenated in that order | Local RX handshake |
| patch_local | Local backup slots | PDC matrix channels | Failover sample enable |
| patch_aes, patch_pcie, patch_lvds | Transport TX channels | Post-failover local slots | Local TX handshake |

A source retains one unread frame. A simultaneous read and arrival consumes
the old frame and queues the new one. Without a queued frame a simultaneous
arrival passes through. A missing frame contributes zero. An unconsumed frame
is replaced on overrun. Each TX holds one frame through backpressure, drops
new arrivals while blocked, and can refill on the consumption edge. Sticky
patch_rx_overrun and patch_tx_overrun bits 0, 1 and 2 identify AES67, PCIe
and LVDS respectively and clear on reset. These buffers require synchronized
rates. They do not perform sample-rate conversion or compensate link latency.

Run python tools/test_mixer_fpga_top.py and python tools/test_dsp_fpga_lower_interop.py
in the pinned environment. The patch test injects decoded samples at transport
boundaries. Physical link synchronization, board wiring, and routed timing
remain PENDING_MEASUREMENT. The map ports require a synchronous controller.
