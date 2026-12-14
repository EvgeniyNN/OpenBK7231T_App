# ChannelHistory v0.2 experimental
BK7231N / simulator. Only monitoring; no protection or relay writes.
Start and configure (live):
```
startDriver ChannelHistory
history_config 900 7 12 17
history_persist 1
```
Bench mode: use history_config 10 7 12 17 1, then history_persist 1. Test files chht0.bin/chht1.bin are separate from live chh0.bin/chh1.bin. Use setChannel for simulated readings. Disable persistence with history_persist 0 or stopDriver ChannelHistory before OTA, filesystem format/unmount/resize, or direct file modification. Do not edit journal files while active. Back up LittleFS before OTA. Keep the known-good QIO and full backup. No mains during bench tests.
Live mode accepts mapped RAW_VCPPfF voltage reports; values older than 30 seconds are excluded, two fresh zero reports required. Zero mask records that raw zero was received during a window; N/A means no valid samples. Test mode reads raw channel values directly. Time is device uptime, not UTC. 44-byte records with CRC16, two files each capped at 80 records, latest 96 in RAM; rotation retains approximately 20–40 hours at 15 min intervals on disk (actual capacity depends on LittleFS). If any record fails CRC or I/O, persistence stops without formatting or automatically deleting corrupt files. Existing logs should be exported and removed when channel mapping or interval semantics change. No emergency power-loss flush, event journal or energy history yet. The BK7231N LittleFS API has per-operation locking; mount/unmount/format/OTA must not be concurrent with logging. Windows simulator storage does not receive this SDK lock change. No hardware verification yet.

## v0.3
Offline history page `/api/history`, CSV `/api/history.csv`; 160 records max in RAM, same v0.2 files and CRC. No automatic page refresh; explicit refresh and phase/statistic checkboxes. Sequence number is horizontal axis, not wall clock. Gaps across sessions and missing samples. The HTTP snapshot uses heap (about 7 KiB) and releases driver mutex before network sends. Keep existing autoexec.bat; interval remains configured there. No emergency flush or event/energy journal yet. Hardware testing required.

## v0.4
Periodic read-only TuyaMCU state query every 10 seconds when normal handshake is valid; freshness 60 seconds. Gauge states and age, end stops, compact EARU main page, preserved diagnostic disclosure state, CSV legend. No on-disk changes. Table shows last reported raw channel values with configured EARU unit conversions; voltage validity shown on gauges. Requires hardware verification.

## v0.5 experimental
Read-only incoming DP1/110 energy, DP9 raw bitmap, DP16 reported relay, phase/range and voltage telemetry events. Separate mixed event/energy ring: 96 x 28 bytes RAM, two files chhe0.bin/chhe1.bin up to 48 records each, CRC16. Writes queued and performed one per second. Conservative free-block guard disables auxiliary persistence if fewer than three free blocks; RAM logging remains available. No filesystem resize or deletion of voltage history. Energy baseline per session/gap; unknown delta marked UINT32_MAX. No claimed DP9 bit meanings, actual protection thresholds, daily totals or absolute timestamps. Session start is not physical boot. Settings still use autoexec.bat. Test mode does not produce live events. Hardware verification required.

## v0.5.1
Readable event descriptions, filters, HH:MM:SS uptime, hex DP9, separate energy page with interval bars and known retained deltas. Same binary and CSV formats. Free block estimate refreshed every 30 s; automatic retry every 60 s only for the pre-write reserve guard, not ambiguous write/close failures. Counter decrease and stale gaps invalidate energy baseline immediately on incoming reports. No persistent web settings yet. No calendar time. Hardware verification pending.
