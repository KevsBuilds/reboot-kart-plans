# Parts list and estimated prices

Source: the team's ClickUp BOM as of the Rev V blueprint (Nov 30, 2026). **All prices are estimates until measured and ordered.** Every part is priced as if you buy it, even ones our team already owns. Tiers are explained in [tiers.md](tiers.md).

| Item | Tier | Low | High |
|---|---|---:|---:|
| Gyroor hoverboard (one; our BOM line also covers spares, so re-confirm the Gyroor-only price) | Base | $40 | $40 |
| ST-Link, SD card, ESP32 board, wire, resistors (counted at full price) | Base | $15 | $20 |
| 6061 square tube 1.5 x 1/8, two 8 ft sticks | Base | $80 | $120 |
| Gusset and tray plate (free if shop offcuts), saddle block bar | Base | $10 | $50 |
| Frame bolts (~70 sets), axle-block bolts and sleeves | Base | $30 | $45 |
| Plywood floor, seat rails + brace, battery straps | Base | $35 | $45 |
| Casters, 5 in polyurethane, 2 | Base | $20 | $30 |
| Steering rod + bearings, AS5600, wheel buttons and inserts, fwd/rev switch | Base | $23 | $38 |
| Hall thumb throttle + Hall brake trigger | Base | $12 | $16 |
| Kill-switch remote + buck converter | Base | $10 | $20 |
| 30 A fuse + holder, disconnect switch, ring terminals | Base | $50 | $55 |
| PETG, side pod plastic, EMT bumper (do side pods last) | Base | $40 | $60 |
| **Base subtotal** | | **$365** | **$539** |
| Brake load cell (150 kg) + HX711 | Upgrade | $14 | $14 |
| Dashboard screen + distance sensor (TF-Luna) | Upgrade | $15 | $38 |
| **Upgrade subtotal** | | **$29** | **$52** |
| **Total (base + upgrade)** | | **$394** | **$591** |

The split of the combined throttle/brake and screen/sensor/kill-switch lines between tiers is our estimate; the BOM lists them as single lines.

## What our team already has (no school order needed)
For now we already have these in hand, so the school does not need to order them: the Gyroor hoverboard (bought, ~$40), the ST-Link, SD card, ESP32 board, wire and resistors, the donated battery and the donated seat. They are still priced above so the plans show the real cost of a build.

## Battery and charger
Not counted. We only needed a separate battery and charger because our hoverboard came without its battery. Our Bioenno LiFePO4 pack is donated. A builder with a complete hoverboard can start from its original battery and charger. Our firmware's battery limits are set for the 12S LiFePO4 pack, so a different pack needs them changed and re-checked before driving.

## Not in the totals
| Item | Estimate |
|---|---|
| Mechanical backup brake (cables, springs, pads, switch). **Needed for the base tier too.** | $20 to $30 |
| PCB shipping | not yet priced |
| Battery and charger | not counted (see below) |
| Optional: LED strip set | $15 to $20 |
| Optional: foot throttle pedal | $10 to $15 |
| Fallback only: ZS-X11H controllers | $20 to $30 |

## Does it come in under $400?
Not yet. Base plus the mechanical brake is about **$385 to $569**, so only the low end is under $400. To stay under:
1. Get gusset and tray plate from shop offcuts (saves up to $40).
2. Print the steering wheel.
3. Build the side pods last, and skip them if the budget is tight.
4. No fallback controllers.
5. Re-price the tube (the biggest line) and the casters before ordering.
