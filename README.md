# Mobility-Aware MPR Selection for OLSR (3D LET) in ns-3

ns-3 implementation comparing **Standard OLSR** (`standard`) against **3D Link Expiration Time (LET) MPR-filtered OLSR** (`let`), based on the 3D LET concept from Gangopadhyay & Jain (*IEEE Transactions on Vehicular Technology*, vol. 72, no. 9, pp. 12087–12098, Sept. 2023).

- **Simulator & build system:** `ns-3.49` (`./ns3`, CMake + Ninja, `optimized` profile).
- **Modes implemented:** `standard` (stock `ns3::olsr::RoutingProtocol`) and `let` (standard OLSR with 3D LET filtering inside `MprComputation()`).
- **Scope:** ETX, residual energy models, node-degree weighted cost $W_i$, P-OLSR, and improved OLSR-ETX are not included; this study isolates 3D LET filtering in MPR selection.

---

## Repository Contents

- Modified `ns-3` OLSR module files:
  - `ns-3-dev/src/olsr/CMakeLists.txt`
  - `ns-3-dev/src/olsr/model/olsr-routing-protocol.h`
  - `ns-3-dev/src/olsr/model/olsr-routing-protocol.cc`
- `fanet-olsr-let.cc` — ns-3 FANET simulation script (`standard` vs. `let`, FlowMonitor excluding UDP port `698`, OLSR counters, connectivity and speed sampler).
- `scripts/run_experiments.py` — paired 5-seed experiment runner for both `3000×3000×3000 m` and `1500×1500×300 m` 3D scenarios.
- `scripts/plot_results.py` — generates side-by-side PNG plots with mean ± std error bars.
- `results/` — `raw.csv`, `summary.csv` (`3000×3000×3000 m`), `connected_raw.csv`, `connected_summary.csv` (`1500×1500×300 m`), and `pilot.csv`.
- `plots/` — `pdr.png`, `throughput.png`, `delay.png`, `overhead.png`, and `plots/connected/` for the `1500×1500×300 m` scenario.

---

## Build, Run, and Plot Commands

```bash
# 1. Configure and build ns-3 (minimal required modules)
cd ns-3-dev
./ns3 configure -G Ninja --build-profile=optimized \
  --enable-modules="olsr,wifi,mobility,internet,applications,flow-monitor" \
  --disable-examples --disable-tests
./ns3 build

# 2. Run a single simulation (30 nodes, 20 m/s, LET mode)
./ns3 run "fanet-olsr-let --mode=let --nNodes=30 --speed=20 --letThreshold=2 --seed=1 --printHeader=true"

# 3. Run full paired sweeps (3000x3000x3000 m and 1500x1500x300 m, 5 seeds)
cd ..
.venv/bin/python3 scripts/run_experiments.py

# 4. Generate PNG plots
.venv/bin/python3 scripts/plot_results.py
```

---

## `olsr-header` Reserved Field Analysis

Audit of `ns-3-dev/src/olsr/model/olsr-header.h` and `olsr-header.cc` (RFC 3626 format):

| Header Section | Fixed Size | Reserved Field | Available Space | Fits 3D `(x, y, z, vx, vy, vz)`? |
| --- | --- | --- | --- | --- |
| `PacketHeader` | 4 bytes | None | 0 bytes (0 bits) | No |
| `MessageHeader` (common) | 12 bytes | None | 0 bytes (0 bits) | No |
| `MessageHeader::Hello` (fixed) | 4 bytes | `Reserved` (`WriteU16(0)`) | 2 bytes (16 bits) | No (requires 24 B as `float`, 48 B as `double`, or ≥ 12 B at 16-bit fixed-point) |
| `Hello::LinkMessage` (per group) | 4 + 4·k bytes | `Reserved` (`WriteU8(0)`) | 1 byte (8 bits), absent when 0 neighbors | No |

**Design decision:** `olsr-header.h` and `olsr-header.cc` remain unmodified, preserving the RFC 3626 packet format. Each node records its `(x, y, z)` position, `(vx, vy, vz)` velocity, and timestamp into a shared simulator-level table (`RoutingProtocol::GetMobilitySnapshots()`) whenever `SendHello()` executes in `let` mode (note: because mobility data is shared via this simulator table rather than transmitted over the air, its transmission overhead and packet loss are not modeled). During `MprComputation()`, each neighbor's stored position is forward-extrapolated by $\Delta t = t_{\text{now}} - t_{\text{snapshot}}$ ($p_j(t_{\text{now}}) = p_j + v_j \Delta t$) so both nodes are evaluated at the same instant.

---

## 3D LET Formulation & Threshold Selection

In Gangopadhyay & Jain (2023), Eq. (3) contains typographical errors (`l` printed as `1`/`12`, and `b` omitted in `l = 2ae + 2f + 2cg`). Solving $\|(p_i - p_j) + t(v_i - v_j)\|^2 = r^2$ gives:

- $a = x_i - x_j,\; b = y_i - y_j,\; c = z_i - z_j$
- $e = v_{x,i} - v_{x,j},\; f = v_{y,i} - v_{y,j},\; g = v_{z,i} - v_{z,j}$
- $k = e^2 + f^2 + g^2,\; l = 2(ae + bf + cg),\; m = a^2 + b^2 + c^2 - r^2$
- If $m \ge 0$ (at or outside range $r$): $\mathrm{LET} = -1.0$.
- If $m < 0$ and $k \le 10^{-12}$ (identical velocity vector inside $r$): $\mathrm{LET} = +\infty$.
- Otherwise: $\mathrm{LET} = \frac{-l + \sqrt{l^2 - 4km}}{2k}$.

Note: Two separating nodes that are still within radius $r$ ($m < 0$) yield a smaller *positive* LET rather than a negative value; `-1.0` occurs only once $m \ge 0$. A positive `LetThreshold` is therefore required to filter separating in-range links before link breakage.

### Threshold Pilot (`nNodes = 30`, `speed = 30 m/s`, 3 seeds, `results/pilot.csv`)

Measured in the connected `1500×1500×300 m` scenario:

| Mode | `LetThreshold` (s) | PDR (%) | Throughput (Kbps) | Delay (ms) | Routing Overhead | `let_filtered_count` | `uncovered_n2_count` |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `standard` | — | 45.10 | 37.00 | 7.67 | 2.76 | 0 | 0 |
| `let` | 0.0 | 45.24 | 37.07 | 8.90 | 3.24 | 88,491 | 54,810 |
| `let` | **2.0** | **46.88** | **38.45** | **8.24** | **3.48** | **132,412** | **79,748** |
| `let` | 5.0 | 45.54 | 37.31 | 9.72 | 3.55 | 201,645 | 116,692 |
| `let` | 10.0 | 44.27 | 36.31 | 8.20 | 2.68 | 316,606 | 199,428 |

`LetThreshold = 2.0 s` (equal to `HelloInterval`) is the clear peak in PDR (`46.88%`, `+1.78 pp` over standard OLSR) and throughput (`38.45 Kbps`) while yielding lower delay than `0.0 s` and `5.0 s`; `10.0 s` over-filters candidates and degrades PDR below standard OLSR.

---

## Simulation Parameters

| Parameter | Value | Notes |
| --- | --- | --- |
| Simulator | `ns-3.49` (`./ns3`, optimized) | Reference paper used `ns-3.33` |
| Radio propagation | `RangePropagationLossModel` (`MaxRange = 500.0 m`) | Matches $r = 500\text{ m}$ in LET |
| MAC / PHY | IEEE 802.11b ad-hoc, `ConstantRateWifiManager` (`DsssRate2Mbps`) | Fixed DataMode & ControlMode |
| OLSR `HelloInterval` / `TcInterval` | `2.0 s` / `5.0 s` | RFC 3626 defaults |
| `LetThreshold` / `TxRange` | `2.0 s` / `500.0 m` | Selected via pilot sweep |
| 3D mobility | `GaussMarkovMobilityModel` (`TimeStep = 1.0 s`, `Alpha = 0.85`, `MeanVelocity = v`, `NormalVelocity` $\sigma = 0.05v$, bound $0.15v$, `MeanPitch` $\in [-0.2, 0.2]$ rad) | Measured average speed within ~0.2% of target $v$ |
| Traffic flows | `5` disjoint UDP CBR pairs (`0→N-1`, ..., `4→N-5`), ports `9000–9004` | Consistent across `10–50` nodes |
| Packet size & rate | `512 B` payload, `0.25 s` interval (`4 pkt/s` = `16.384 kbps`/flow) | `9,400` application packets generated per run |
| Simulation & traffic window | Traffic `t ∈ [20 s, 490 s]`, `simTime = 500 s` | 20 s warm-up, 10 s drain |
| Throughput definition | `received_payload_bits / (lastRxTime - firstTxTime) / 1000` | FlowMonitor data flows only (UDP port `698` excluded) |
| Delay definition | `sum(delay) / rxPackets * 1000` (`NaN` if `rxPackets == 0`) | Never reported as `0` when 0 packets received |
| Routing overhead | `(HELLO_tx + TC_tx) / data_packets_sent` | `TC_tx` includes originated and forwarded TC messages |
| Random seeds | `5` paired seeds (`RngRun = 1..5`) | Identical seeds for `standard` and `let` |
| Simulation areas | `3000×3000×3000 m` and `1500×1500×300 m` | Full node-count and speed sweeps on both |

---

## Summary of Results

1. **`3000×3000×3000 m` scenario (`results/summary.csv`, `plots/`):**
   A `500 m` sphere occupies ~1.94% of the $3000^3\text{ m}^3$ volume. Measured average node degree ranges from **0.16** (10 nodes) to **0.78** (50 nodes), with 2-hop neighbor existence between **1.5%** and **20.8%**. Because the topology is mostly partitioned, both `standard` and `let` yield **1.18%–3.53% PDR** with negligible difference.
2. **Connected `1500×1500×300 m` scenario (`results/connected_summary.csv`, `plots/connected/`):**
   Average node degree ranges from **2.27** to **12.14**, with **66.2%–99.9%** 2-hop neighbor existence. `let` achieved a higher mean PDR (`+0.44` to `+1.78` percentage points) and mean throughput in all 10 tested `(nNodes, speed)` configurations (e.g., `57.43%` vs. `55.79%` at 30 nodes / 20 m/s; `66.13%` vs. `64.43%` at 50 nodes / 20 m/s; `35.26%` vs. `34.04%` at 30 nodes / 50 m/s), although the gains are small and only 5 of 10 settings are statistically significant ($p < 0.05$, paired $t$-test with 5 seeds). Routing overhead increases (`3.41` vs. `2.76` at 30 nodes / 20 m/s), likely due to larger MPR sets when unstable high-degree candidates are filtered out, while delay is slightly lower at 20–30 m/s (`9.12` vs. `9.27 ms` and `8.78` vs. `8.91 ms`) and higher at high density (`13.82` vs. `11.45 ms` at 50 nodes).
