# CertiLiDAR

**Which LiDAR rays can still change the next longitudinal command?** CertiLiDAR answers this question before requesting a complete scan. It uses the geometry of a quantized controller to skip directions that cannot affect the result.

[Quick start](#quick-start) · [Recorded results](#recorded-results) · [Download the data](#download-the-data) · [Reproduce a run](#reproduce-a-run)

In a MetaDrive comparison across **2,400 paired scenes**, the adaptive policy queried **85.12 of 240 rays** per decision on average. The single-batch policy queried a few more rays and finished sooner. Both reproduced the dense command on **645,879 frozen states** in the ablation run.

## How it works

For each direction, the controller precomputes the smallest score attainable over all quantized range bins. It orders directions by this lower bound. At each decision, speed, route curvature and junction proximity determine which directions could still affect the command.

| Policy | How it selects rays | When to use it |
| --- | --- | --- |
| Dense240 | Reads the entire scan in one call | Establish the reference command |
| Support | Requests all potentially influential directions in one batch | Minimize repeated calls to the simulated sensor |
| Exact | Updates the command and the remaining bound after each batch | Reduce ray queries while preserving the synchronous command |
| Bounded60 | Stops at a gap of 0.025 or a budget of 60 rays | Study the effect of a hard query budget |

```mermaid
flowchart TD
    A[Speed and route geometry] --> B[Order rays by minimum possible score]
    B --> C[Start with the free command]
    C --> D{Can an unread ray lower the command?}
    D -->|Yes| E[Read the next batch]
    E --> F[Update the command and bound]
    F --> D
    D -->|No| G[Return the certified command]
```

The diagram describes **Exact**. Its first batch contains at most 12 rays and later batches contain at most 48.

Let $U$ be the command computed from the observed rays and $L$ the lowest possible command contribution from any unread direction. The full-scan command $u_*$ satisfies

$$
0 \\le U-u_* \\le \\max(0,U-L).
$$

A zero gap certifies equality for this controller on a fixed, synchronous scan. When all rays have been read, the gap is zero by definition. **Bounded60** can exhaust its budget with a positive residual above tolerance. The code records that residual.

## Quick start

Use **64-bit Python 3.11** (recommended) or 3.10. Setup needs an internet connection and approximately 2 GB of free space for packages and assets, plus space for results. The launcher installs packages under `.deps/` without changing the global Python installation.

### Windows

Open PowerShell in the repository root and run these commands one at a time.

```powershell
.\01_SETUP.bat
.\02_SMOKE.bat
.\03_PILOT.bat
```

### Python command line

Use the same Python interpreter for every step. On Windows, `py -3.11` can replace `python3.11`.

```bash
python3.11 local.py setup
python3.11 local.py selftest
python3.11 local.py smoke
python3.11 local.py pilot
```

Setup downloads and verifies the MetaDrive 0.4.3 assets, then runs environment diagnostics. The self-test checks 15,000 comparisons across 3,000 synthetic states. After the pilot, open `results/pilot/report.txt` and `results/pilot/overview.png`.

## Recorded results

The main and ablation campaigns each cover eight layouts, three traffic densities (0.10, 0.22 and 0.35), 100 seeds (11000–11099) and six methods. They share the same 2,400 scene identifiers. Dense240 and Exact appear in both, giving **28,800 episodes across ten distinct methods**.

### Closed-loop performance

| Campaign | Policy | Mean rays | Mean loop (µs) | Mean episode P95 (µs) | Arrivals without incident | Crashes |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| Main | Dense240 | 240.00 | 1,136.92 | 1,453.93 | 1,650 | 232 |
| Main | Exact | 85.12 | 694.36 | 1,023.35 | 1,650 | 232 |
| Ablation | Dense240 | 240.00 | 1,404.41 | 1,845.67 | 1,650 | 232 |
| Ablation | Support | 87.51 | **692.87** | **993.69** | 1,650 | 232 |
| Ablation | Exact | **85.12** | 814.90 | 1,207.14 | 1,650 | 232 |

Each row represents 2,400 episodes. The loop includes guidance, ray selection, sensing and longitudinal control. It excludes the simulator step. Timing excludes the first ten decisions of each episode. Compare methods within a campaign because absolute timing varies between runs.

- **Query count** fell by 64.53% for Exact relative to Dense240 in both campaigns.
- **Loop time** fell by 38.93% in the main run and 41.98% in the ablation run. Including the simulator step reduced the main-run saving to 4.35%.
- **Batching** explains part of the trade-off. In the ablation run, Exact used 2.39 fewer rays on average than Support but took 122.03 µs longer. The paired 95% bootstrap interval for the extra time was 117.98–125.77 µs.

### Same-state replay

The replay feeds each selector the same recorded dense scans and controller states. The table lists selected comparisons from the ablation run. Each method was evaluated on 645,879 states.

| Selector | Mean rays per state | Commands outside tolerance | Certified within 0.025 |
| --- | ---: | ---: | ---: |
| Exact | 79.84 | 0 | 100% |
| Support | 82.32 | 0 | 100% |
| Frontal selection at the Exact count | 79.84 | 282 | 93.90% |
| Risk60 | 60.00 | 5,949 | 3.22% |
| Bounded60 | 53.30 | 12,943 | 74.38% |
| Uniform120 | 120.00 | 26,379 | 0.50% |

Replay weights each state equally. Closed-loop means weight each episode equally. The matched frontal comparison uses the query count from Exact to isolate the effect of angular selection.

**Scope of the guarantee.** Agreement on a frozen scan does not imply identical trajectories or safe driving. Exact and Dense240 had matching trajectory fingerprints in 2,396 of 2,400 pairs in each campaign. In an offline test on 24 retained traces, delaying the first batch by 100 ms caused 297 of 6,753 commands to exceed tolerance. The timings measure simulation software. Physical scanner latency, energy use and vehicle safety were not evaluated.

## Download the data

Download **all three volumes** into the same folder, keeping their original names.

| Volume | Bytes |
| --- | ---: |
| [results.part1.rar](results.part1.rar) | 20,971,520 |
| [results.part2.rar](results.part2.rar) | 20,971,520 |
| [results.part3.rar](results.part3.rar) | 16,684,752 |

Open `results.part1.rar` in a multipart RAR5 extractor such as 7-Zip or WinRAR and extract once. The extractor reads the other volumes automatically. Use a separate destination, for example `archive/`, to keep the recorded data separate from new runs.

Start with `archive/results/paper/report.txt` for the main campaign and `archive/results/ablation/report.txt` for the ablation. The archive also contains the smoke, pilot, check and sensor outputs.

| File or directory inside a campaign | Contents |
| --- | --- |
| `manifest.json`, `plan.csv` | Configuration, environment and expected episodes |
| `episodes.csv`, `summary.csv`, `by_condition.csv` | Per-episode, aggregate and condition-level metrics |
| `paired.csv`, `pair_audit.csv` | Paired differences, intervals and trajectory checks |
| `audit_summary.csv`, `same_state.csv` | Command errors and certificate coverage |
| `age_summary.csv`, `age_by_trace.csv` | First-batch delay sensitivity |
| `records/`, `traces/` | Episode checkpoints and sampled numerical traces |
| `share.zip` | Compact review files and source snapshot |

<details>
<summary>SHA-256 checksums for the three RAR volumes</summary>

```text
2980e965355c66ac7a4722809fd64b644eac8ca0b2c2db249436eaf61ec670fe  results.part1.rar
02c6771b21ea7239bc2f40b5af778fd0d74a81235208f75b53bbb33348988c48  results.part2.rar
275b90d900a3bda503a9f68ff3dcac110b79a88b54aac97939077cff23964142  results.part3.rar
```

On Windows, run `Get-FileHash -Algorithm SHA256 -Path .\results.part*.rar`. The root `SHA256SUMS.txt` describes the original development package, including example files omitted from this repository. Use the values above for the published volumes.

</details>

## Reproduce a run

| Windows launcher | Python profile | Purpose | Episodes |
| --- | --- | --- | ---: |
| [01_SETUP.bat](01_SETUP.bat) | `setup` | Install local dependencies and run diagnostics | — |
| [02_SMOKE.bat](02_SMOKE.bat) | `smoke` | Verify the simulation pipeline | 6 |
| [03_PILOT.bat](03_PILOT.bat) | `pilot` | Inspect a small paired comparison | 144 |
| [04_CHECK.bat](04_CHECK.bat) | `check` | Compare ten selectors | 160 |
| [05_SENSOR.bat](05_SENSOR.bat) | `sensor` | Compare simulated sensor interfaces | — |
| [06_PAPER.bat](06_PAPER.bat) | `paper` | Run the main benchmark | 14,400 |
| [07_ABLATION.bat](07_ABLATION.bat) | `ablation` | Evaluate alternative selection rules | 14,400 |

For a short custom run with a separate output directory.

```bash
python3.11 local.py pilot --seeds 1 --horizon 200 --output results/quick
python3.11 local.py report --output results/quick
```

For both full campaigns, use one worker on an idle machine when comparing timings.

```bash
python3.11 local.py paper --workers 1
python3.11 local.py ablation --workers 1
```

**Resume an interrupted run.** Press Ctrl+C and rerun the same episode command with the same configuration and output directory. Completed episode records are validated and reused. The sensor diagnostic runs again from the start. Keep the original records and sampled traces to regenerate reports or resume a campaign. A compact ZIP alone is insufficient.

## Implementation

- [beamstudy.py](beamstudy.py) implements the controller, query policies, simulation, replay and statistical analysis.
- [local.py](local.py) manages the local runtime and checks simulator assets.
- [launch.cmd](launch.cmd) selects a compatible Python interpreter on Windows.
- [requirements.txt](requirements.txt) lists the pinned simulation dependencies.

**Author** · [Vitor Amadeu Souza](https://github.com/vitor-souza-ime)
