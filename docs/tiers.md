# Build tiers

Two ways to build Reboot Kart. Both use the same PCB, firmware and safety rules (kill switch, brake overrides throttle, 4 / 7 / 7.5 mph speed modes). The **base** tier is estimated at $706 to $1,038, over our original $400 target. That **does not include the battery** (our pack is donated). See [parts-list.md](parts-list.md).

## Base tier (cheapest)
| System | Part |
|---|---|
| Throttle | KY-035 (49E linear Hall) magnetic foot pedal, right foot (J7, 3.3 V) |
| Brake | Hall foot brake pedal, left foot (J8, Hall build) + mechanical foot brake as backup (no grip controls) |
| Steering | Steering wheel + AS5600 angle sensor (J9) |
| Display | Small display or status LEDs (MSP3525 screen is optional) |
| Obstacle sensing | None |
| Lighting | Brake light recommended (J13 strip, ~$15-20) |
| Frame | 1.5 in aluminum, or a cheaper tube you have tested (steel, 1-1.25 in) |
| Salvage | Used steering, spindles, wheels and tires where possible |

## Upgraded tier (our team kart)
| System | Part |
|---|---|
| Throttle | KY-035 (49E linear Hall) magnetic foot pedal, right foot (J7, 3.3 V) |
| Brake | One foot pedal: 150 kg load cell + HX711 (J8, load-cell build) for proportional electronic braking, with the end of travel pulling a cable to mechanical tire scrub pads |
| Display | MSP3525 3.5 in IPS screen (J10) |
| Obstacle sensing | Not in the first build (J12 left empty; TF-Luna dropped to save cost) |
| Lighting | Brake/tail/reverse lights on the J13 strip, own fused buck ([lights.md](lights.md)) |

## Battery (not in either tier's price)
Any 12S LiFePO4 pack, 43.8 V full charge, with a BMS rated for the load and a fuse at the pack end. Use the charger made for that pack. See the main README safety notes.

## Brake build option (same PCB, J8)
Pick one brake input per kart. The board and the firmware build must match.

| | Base: Hall foot brake pedal | Upgrade: load-cell pedal |
|---|---|---|
| JP4 shunt | 2-3 (5 V) | 1-2 (3.3 V, default) |
| R8 12k + C5 100n | Fit both | Leave empty |
| R7 10k | Fit | Fit |
| Firmware | `pio run -e hall` (in `esp32/controller`) | `pio run -e loadcell` |

> Never run the HX711 on 5 V (JP4 2-3): its 5 V output can damage the ESP32. If the wrong build is flashed or a part is wrong, the kart detects a brake fault and will not drive.
