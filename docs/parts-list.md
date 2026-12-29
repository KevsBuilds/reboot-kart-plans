# Parts list and estimated prices

Source: the team's ClickUp BOM as of the Rev V blueprint (Nov 30, 2026). **All prices are estimates until measured and ordered.** Every part is priced as if you buy it, even ones our team already owns. Tiers are explained in [tiers.md](tiers.md).

| Item | Tier | Low | High |
|---|---|---:|---:|
| Gyroor hoverboard (one) | Base | $20 | $20 |
| ST-Link, SD card, ESP32 board, wire, resistors | Base | $15 | $20 |
| 6061 square tube 1.5 x 1/8, two 8 ft sticks | Base | $80 | $120 |
| Gusset and tray plate (free if shop offcuts), saddle block bar | Base | $10 | $50 |
| Frame bolts (~70 sets), axle-block bolts and sleeves | Base | $30 | $45 |
| Plywood floor, seat rails + brace, battery hold-down: two 1 in cam-buckle straps + 2 steel angle anchors (1.5 x 1.5 x 1/8, bolted through the frame gussets) | Base | $35 | $45 |
| Casters, 5 in polyurethane, 2 | Base | $20 | $30 |
| Steering rod + bearings, AS5600, wheel buttons and inserts, fwd/rev switch | Base | $23 | $38 |
| KY-035 (49E Hall) foot throttle + Hall foot brake pedal (no grip controls) | Base | $12 | $16 |
| Kill-switch remote + buck converter | Base | $10 | $20 |
| 30 A fuse + holder, disconnect switch, ring terminals | Base | $50 | $55 |
| EMT bumper | Base | $5 | $10 |
| Mechanical backup brake (curved 6061 aluminum shoes from offcut $0, 2 independent bike cables + springs, 4 pad-arm contact switches: 2 per arm, matched pairs picked from a 10-pack) | Base | $20 | $30 |
| **Base subtotal** | | **$330** | **$499** |
| Brake load cell (150 kg) + HX711 | Upgrade | $14 | $14 |
| Dashboard screen (MSP3525) | Upgrade | $15 | $20 |
| PETG and side pod plastic (build the side pods last) | Upgrade | $35 | $50 |
| **Upgrade subtotal** | | **$64** | **$84** |
| **Total (base + upgrade)** | | **$394** | **$583** |

The BOM lists some of these as single lines. We split them between tiers by estimate: throttle/brake vs load cell, screen/sensor vs kill switch/buck (the sensor is now dropped, see below), and EMT bumper vs PETG/side pods.

## What our team already has (no school order needed)
For now we already have these in hand, so the school does not need to order them: the Gyroor hoverboard, the ST-Link, SD card, ESP32 board, wire and resistors, the donated battery and the donated seat. They are still priced above so the plans show the real cost of a build.

## Battery and charger
Not counted. We only needed a separate battery and charger because our hoverboard came without its battery. Our Bioenno LiFePO4 pack is donated. A builder with a complete hoverboard can start from its original battery and charger. Our firmware's battery limits are set for the 12S LiFePO4 pack, so a different pack needs them changed and re-checked before driving.

## Dropped from the first build
The TF-Luna distance sensor (auto braking, about $25) is not in the first build. J12 stays empty. If we add one later, a UART ultrasonic sensor (about $10 to $15) fits J12 without a PCB change, but it is better for a warning than a hard stop at 10 mph. Brake behavior needs sign-off before any firmware uses it.

## Not in the totals
| Item | Estimate |
|---|---|
| PCB shipping | not yet priced |
| Primary motor controllers: 2x Flipsky 75100 VESC ($65 each, replaces Gen2.x boards) | $130 |
| Optional: LED strip set | $15 to $20 |

## Does it come in under $400?
The base build is **$330 to $499**, so it is under $400 only at the low end. To get the high end down:
1. Get gusset and tray plate from shop offcuts (saves up to $40).
2. Print the steering wheel.
3. No fallback controllers.
4. Re-price the tube (the biggest line) and the casters before ordering.
