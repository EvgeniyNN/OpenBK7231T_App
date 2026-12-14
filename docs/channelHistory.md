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
