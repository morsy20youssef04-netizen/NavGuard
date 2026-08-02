# NavGuard Verification Report

Generated 2026-08-02 22:39

## Campaign

- Trials: 300 attacked, 200 clean
- Attack onset: uniform 120-180 s
- Jamming: 6-12 dB C/N0 reduction
- Replay: 1-5 s delay
- Spoofing: 0.5-3.0 m/s pull-off, uniform random direction
- Alarm threshold: 0.67, 3 s dwell, 30 s priming

## Headline results

| Metric | Value |
|---|---|
| Detection rate | 0.910 |
| False alarm rate | 0.020 |
| Median time to detect | 39.2 s |
| Median error at detection | 44.2 m |

## By attack type

| Type | n | Pd | Median t_detect | Median error |
|---|---|---|---|---|
| jam | 100 | 1.000 | 42.2 s | 2.2 m |
| replay | 100 | 1.000 | 25.6 s | 59.8 m |
| spoof | 100 | 0.730 | 40.7 s | 87.6 m |

## Known limits

- Spoofing misses concentrate below 1 m/s pull-off. At 0.5 m/s the
  injected error grows 0.1 m between fixes against 2-6 m of ranging
  noise, which is below the detectable floor for this window length.
- Jamming detection time is flat across strength, because the
  signal-quality detector is dominated by satellite-count loss - a
  threshold effect. Latency is set by the fusion time constant.
- No wind or multipath. Both would raise the false alarm rate of the
  IMU-versus-GNSS consistency detector.
- Attacks are non-adaptive. A spoofer that varied its rate to stay
  below the threshold is not modelled.
