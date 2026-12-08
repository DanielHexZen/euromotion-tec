# session_102546 (2026-12-04)

- build: b21df3c fw 0.7 (phase7, 180 parameters)
- started 10:11:45, length 841 s
- port `radio` (radio, 19200 Bd): mode at end bin; HELLO fw 0.7 hash b21df3c course ''
- port `usb` (usb, 115200 Bd): mode at end text; HELLO fw 0.7 hash b21df3c course ''

## Link statistics `radio`

```
frames ok 2287 (unknown type or length 0); dropped: crc 2, cobs 5, oversize 0, runt 0, vid 0
per type: ack 2, event 30, hello 3, param_val 17, telem_fast 2012, telem_slow 223
seq: received 2287, lost 6, duplicates 0, resets/reordered 0, frame loss 0.26 % (excluding resets)
```

## Link statistics `usb`

```
frames ok 1198 (unknown type or length 0); dropped: crc 0, cobs 11, oversize 0, runt 0, vid 0
per type: ack 4, event 15, hello 12, param_val 12, telem_fast 1041, telem_slow 114
seq: received 1198, lost 0, duplicates 0, resets/reordered 0, frame loss 0.00 % (excluding resets)
```

## `L` dump (parameters, from the console transcripts)

none: run `L` on a text port (button *Dump L*) during the session

## Parameters changed in this session (params_changed.csv)

| t [s] | port | id | name | old | new | read back | ok |
|---|---|---|---|---|---|---|---|
| 100.7 | usb | 751 | evd_obs_extra | 0.1 | 0.05 | 0.05 | yes |
| 100.7 | usb | 753 | evd_obs_depth | 0.5 | 0.2 | 0.2 | yes |
| 100.7 | usb | 754 | evd_vy_out | 0.15 | 0.2 | 0.2 | yes |
| 100.7 | usb | 759 | evd_en | 0 | 1 | 1 | yes |
| 100.7 | usb | 760 | evd_fly_range | 0 | 0.8 | 0.8 | yes |
| 100.7 | usb | 755 | evd_vy_back | 0.08 | 0.2 | 0.2 | yes |
| 102.7 | usb | 751 | evd_obs_extra | 0.05 | 0.05 | 0.05 | yes |
| 102.7 | usb | 753 | evd_obs_depth | 0.2 | 0.2 | 0.2 | yes |
| 102.7 | usb | 754 | evd_vy_out | 0.2 | 0.2 | 0.2 | yes |
| 102.7 | usb | 755 | evd_vy_back | 0.2 | 0.2 | 0.2 | yes |
| 100.7 | usb | 756 | evd_ay | 0.3 | 0.5 |  | NO |
| 102.7 | usb | 756 | evd_ay | 0.3 | 0.5 |  | NO |
| 102.7 | usb | 759 | evd_en | 1 | 1 |  | NO |
| 102.7 | usb | 760 | evd_fly_range | 0.8 | 0.8 |  | NO |
| 107.9 | usb | 751 | evd_obs_extra | 0.05 | 0.1 | 0.1 | yes |
| 107.9 | usb | 753 | evd_obs_depth | 0.2 | 0.5 | 0.5 | yes |
| 107.9 | usb | 754 | evd_vy_out | 0.2 | 0.15 | 0.15 | yes |
| 107.9 | usb | 755 | evd_vy_back | 0.2 | 0.08 | 0.08 | yes |
| 109.5 | usb | 751 | evd_obs_extra | 0.1 | 0.1 | 0.1 | yes |
| 109.5 | usb | 753 | evd_obs_depth | 0.5 | 0.5 | 0.5 | yes |
| 109.5 | usb | 754 | evd_vy_out | 0.15 | 0.15 | 0.15 | yes |
| 109.5 | usb | 755 | evd_vy_back | 0.08 | 0.08 | 0.08 | yes |
| 111.5 | usb | 751 | evd_obs_extra | 0.1 | 0.05 | 0.05 | yes |
| 111.5 | usb | 753 | evd_obs_depth | 0.5 | 0.2 | 0.2 | yes |
| 111.5 | usb | 754 | evd_vy_out | 0.15 | 0.2 | 0.2 | yes |
| 111.5 | usb | 755 | evd_vy_back | 0.08 | 0.2 | 0.2 | yes |
| 107.9 | usb | 756 | evd_ay | 0.5 | 0.3 |  | NO |
| 107.9 | usb | 759 | evd_en | 1 | 0 |  | NO |
| 107.9 | usb | 760 | evd_fly_range | 0.8 | 0 |  | NO |
| 109.5 | usb | 756 | evd_ay | 0.3 | 0.3 |  | NO |
| 109.5 | usb | 759 | evd_en | 1 | 0 |  | NO |
| 109.5 | usb | 760 | evd_fly_range | 0.8 | 0 |  | NO |
| 111.5 | usb | 756 | evd_ay | 0.3 | 0.5 |  | NO |
| 111.5 | usb | 759 | evd_en | 1 | 1 |  | NO |
| 111.5 | usb | 760 | evd_fly_range | 0.8 | 0.8 |  | NO |
| 358.8 | radio | 754 | evd_vy_out | 0.200000003 | 0.15 | 0.150000006 | yes |
| 358.8 | radio | 755 | evd_vy_back | 0.200000003 | 0.08 | 0.0799999982 | yes |
| 358.8 | radio | 756 | evd_ay | 0.5 | 0.3 | 0.300000012 | yes |
| 358.8 | radio | 759 | evd_en | 1 | 0 | 0 | yes |
| 358.8 | radio | 760 | evd_fly_range | 0.800000012 | 0 | 0 | yes |
| 358.8 | radio | 751 | evd_obs_extra |  | 0.1 |  | NO |
| 358.8 | radio | 753 | evd_obs_depth | 0.200000003 | 0.5 |  | NO |
| 602.7 | usb | 751 | evd_obs_extra | 0.05 | 0.1 | 0.100000001 | yes |
| 602.7 | usb | 755 | evd_vy_back | 0.2 | 0.08 | 0.0799999982 | yes |
| 602.7 | usb | 756 | evd_ay | 0.5 | 0.3 | 0.300000012 | yes |
| 602.7 | usb | 759 | evd_en | 1 | 0 | 0 | yes |
| 602.7 | usb | 760 | evd_fly_range | 0.8 | 0 | 0 | yes |
| 602.7 | usb | 753 | evd_obs_depth | 0.2 | 0.5 |  | NO |
| 602.7 | usb | 754 | evd_vy_out | 0.2 | 0.15 |  | NO |
| 733.0 | usb | 751 | evd_obs_extra | 0.100000001 | 0.05 | 0.05 | yes |
| 733.0 | usb | 753 | evd_obs_depth | 0.5 | 0.2 | 0.2 | yes |
| 733.0 | usb | 754 | evd_vy_out | 0.150000006 | 0.2 | 0.2 | yes |
| 733.0 | usb | 755 | evd_vy_back | 0.0799999982 | 0.2 | 0.2 | yes |
| 733.0 | usb | 756 | evd_ay | 0.300000012 | 0.5 | 0.5 | yes |
| 733.0 | usb | 760 | evd_fly_range | 0 | 0.8 |  | NO |
| 763.6 | usb | 751 | evd_obs_extra | 0.05 | 0.05 | 0.05 | yes |
| 763.6 | usb | 753 | evd_obs_depth | 0.2 | 0.2 | 0.2 | yes |
| 763.6 | usb | 754 | evd_vy_out | 0.2 | 0.2 | 0.2 | yes |
| 763.6 | usb | 755 | evd_vy_back | 0.2 | 0.2 | 0.2 | yes |
| 763.6 | usb | 756 | evd_ay | 0.5 | 0.5 | 0.5 | yes |
| 763.6 | usb | 760 | evd_fly_range | 0 | 0.8 |  | NO |
| 825.0 | usb | 751 | evd_obs_extra | 0.05 | 0.05 | 0.05 | yes |
| 825.0 | usb | 753 | evd_obs_depth | 0.2 | 0.2 | 0.2 | yes |
| 825.0 | usb | 754 | evd_vy_out | 0.2 | 0.2 | 0.2 | yes |
| 825.0 | usb | 755 | evd_vy_back | 0.2 | 0.2 | 0.2 | yes |
| 825.0 | usb | 756 | evd_ay | 0.5 | 0.5 | 0.5 | yes |
| 827.2 | usb | 751 | evd_obs_extra | 0.05 | 0.05 | 0.05 | yes |
| 827.2 | usb | 753 | evd_obs_depth | 0.2 | 0.2 | 0.2 | yes |
| 827.2 | usb | 754 | evd_vy_out | 0.2 | 0.2 | 0.2 | yes |
| 827.2 | usb | 755 | evd_vy_back | 0.2 | 0.2 | 0.2 | yes |
| 827.2 | usb | 756 | evd_ay | 0.5 | 0.5 | 0.5 | yes |
| 825.0 | usb | 759 | evd_en | 0 | 1 |  | NO |
| 825.0 | usb | 760 | evd_fly_range | 0 | 0.8 |  | NO |
| 827.2 | usb | 759 | evd_en | 1 | 1 |  | NO |
| 827.2 | usb | 760 | evd_fly_range | 0 | 0.8 |  | NO |
