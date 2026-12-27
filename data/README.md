# Experimental data

The CSV and parameter JSON are original exports from 11 December 2026 (file stem corrida_20261211_173433). The CSV contains 783 records at a nominal 30 ms logging interval. The JSON records the 10 ms control period and the run parameters.

| Column | Meaning |
|---|---|
| t_s | Logged time in seconds |
| lpos | Estimated line position in mm |
| ref_1, ref_2 | Target wheel speeds in RPM |
| rpmf_1, rpmf_2 | Filtered measured wheel speeds in RPM |
| u_1, u_2 | Signed motor commands in PWM counts |
| lest | Sensor state (1 tracked, 2 lost) |
| fase | Recovery state (0 tracking) |
| L0–L15 | Normalized sensor intensity readings |
| nw0–nw2 | Adaptive line controller weights |
| sat_u1, sat_u2 | Motor saturation indicators |

The sample log shows no lost-line records. Absolute position remains substantial in parts of the run, so this does not imply perfect centering. The file records a telemetry session of 23.49 s, not a timed individual lap. The 6.5 s best lap is a separate user-reported development result. Exact firmware commit and track details for that lap were not recorded here.
