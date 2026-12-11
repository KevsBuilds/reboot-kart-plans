# Reboot Kart plans

**A go-kart built from a dead hoverboard.** Plans and code for Reboot Kart, a drive-by-wire electric go-kart built from a used hoverboard for about $330 to $500 in parts for the base build (battery and charger not included: ours is donated; see [docs/parts-list.md](docs/parts-list.md)). Made by Reboot Engineering, four seniors at Bartlett High School (Illinois), for PLTW Capstone Honors, 2026–27.

Project site and build log: https://kevsbuilds.github.io/RebootKart/

> **Status: in progress.** We're still building and testing. Nothing here is a finished, tested design yet. Files are added as each part is done, and the first full release is planned for May 2027.

## Safety first

This is a student project, not a certified product. It's a vehicle with a lithium battery. Braking is regen from the motor boards plus mechanical tire scrub pads, and there is no braking if power is lost. If you build from these plans, you do so at your own risk. Wear a helmet, keep a spotter on the wireless kill switch, test at walking speed first, and never charge the battery unattended.

Steering is drive-by-wire: the front wheels are free swivel casters and the ESP32 steers by changing the rear wheel speeds, so there is no steering if the controller or the motor boards lose power (a lost steering sensor makes the kart stop). See [docs/steering.md](docs/steering.md).

## What's in here

| Folder | What goes in it | License |
|---|---|---|
| `firmware/` | Which hoverboard firmware we flash and the exact settings we use. Links only; no hoverboard firmware files. | MIT (our notes and settings) |
| `esp32/` | Main controller code (steering, pedals, speed modes, safety rules) and the wireless kill-switch remote. | MIT |
| `cad/` | STEP exports, DXFs for cut parts, drawing PDFs. | CC BY-SA 4.0 |
| `docs/` | Wiring diagram, parts list with prices, build steps, test data. | CC BY-SA 4.0 |

## How it works

- **Drivetrain (updated Dec 10, 2026):** the hoverboard's own hub motors driven by **2x Flipsky 75100 VESC** controllers ($65 each): ESP32 → UART → VESC 1 → CAN → VESC 2. (Reflashed Gen2.x hoverboard boards are kept as "what we tried and learned", not the primary build.)
- **Controls (updated Dec 10, 2026):** a steering wheel with an angle sensor, a **KY-035 (49E linear Hall) magnetic foot throttle pedal** (right foot, J7 / GPIO32, powered from 3.3 V, 1.35–2.60 V fault window, two return springs), and a **Hall foot brake pedal** on J8 (JP4 build; 150 kg load-cell brake pedal optional upgrade) plus a mechanical foot brake as backup — no grip controls. Read by an ESP32 that mixes steer and speed and sends commands over UART → VESC 1 → CAN → VESC 2.
- **Safety:** brake overrides throttle, an out-of-range throttle or brake signal stops the kart, throttle must be zero at power-on, reverse only when stopped, a 10 mph hard cap with speed modes (4 / 7 / 8 mph; sport outdoors only after the brake and caster tests; 7 mph max in the gym and at the showcase), and a wireless kill switch over ESP-NOW that stops the kart after 200 ms without a signal.
- **Lights:** brake, tail and reverse lights on an LED strip (J13), driven by what the controller commands ([docs/lights.md](docs/lights.md)).
- **Battery:** Bioenno Power BLF-3650AS, a 36 V LiFePO4 pack (12S, 43.8 V full), sponsored by [Bioenno Power](https://www.bioennopower.com/). Charged only with a 43.8 V LiFePO4 charger. **Not counted in the $400:** you supply your own 12S LiFePO4 pack (43.8 V full charge, with a BMS rated for the load) and its matching charger.
- **Build tiers:** a **base** build (cheapest, fully safe) and an **upgraded** build (what our team kart uses). See [docs/tiers.md](docs/tiers.md).
- **Frame:** 1.5 in 6061 aluminum square tube bolted together with gusset plates. No welding.

## Licenses

- Code: MIT, see `LICENSE`.
- Plans and docs: CC BY-SA 4.0, see `LICENSE-PLANS`.
- The Gen2.x motor firmware belongs to its authors; see its repo for the license.

Not affiliated with any hoverboard brand. Product and company names belong to their owners.
