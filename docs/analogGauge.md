# AnalogGauge (experimental)
Optional read-only SVG gauges, initially BK7231N and Windows simulator. No external resources, no LittleFS writes, no automatic TuyaMCU queries.

```
startDriver AnalogGauge
gauge_config 7 120 300
gauge_config 12 120 300
gauge_config 17 120 300
``
Up to three channels. Limits are integer engineering units after the channel type divider. Reconfigure an existing channel with the same command. Save commands in autoexec.bat for persistence. Out-of-range values are highlighted and the needle moves to an end stop. Values are last reported channel values, not verified fresh telemetry; this is not a safety alarm. Other channel layouts can use their own labels and limits. Hardware and simulator verification pending.
