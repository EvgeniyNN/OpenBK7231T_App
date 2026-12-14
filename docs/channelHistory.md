# ChannelHistory v0.1 (experimental)

Based on OpenBeken 1.18.325. BK7231N and Windows simulator only.

This prototype samples three raw channels once per driver second callback, aggregates min/mean/max and retains the latest 96 windows in static RAM. It does not write channels, send Tuya commands, write Flash, require Wi-Fi or use NTP. History is lost on restart or reconfiguration. Callback counts are not wall-clock timestamps; stale values and initial zeros are not yet distinguished. No safety claims are made.

After successful CI and bench validation, append to the existing autoexec.bat:

```
startDriver ChannelHistory
history_config 900 7 12 17
```

For short bench tests use 10 instead of 900. The index page shows a collapsible raw history table. EARU voltage channels are in tenths of volts. Stop with stopDriver ChannelHistory. Keep original backup and known-good firmware; test without a load. OTA can erase LittleFS; back up and restore configuration as required.

Next stages: freshness tracking, persistent bounded journal with recovery, event log, offline graphs and export.
Home navigation added.
