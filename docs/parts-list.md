# Parts list and estimated prices

Source: the team's ClickUp BOM as of the Rev V blueprint (Nov 30, 2026), with the controllers, pack power path and backup brake re-priced Dec 29, 2026. **All prices are estimates until measured and ordered**, before tax and shipping. Parts our team already owns are still priced; shop metal is the exception (see the backup brake and gusset lines). Tiers are explained in [tiers.md](tiers.md).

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
| Motor controllers: 2x Flipsky 75100 VESC | Base | $130 | $168 |
| Main fuse at the battery stud (Blue Sea MRBF block + 30 A fuse), disconnect switch, ring terminals | Base | $77 | $110 |
| Contactor, 36-48 V continuous-duty coil (Albright SW80 type) | Base | $58 | $76 |
| Pre-charge resistor, 50 ohm 25 W | Base | $3 | $10 |
| Anderson SB50 connector pair, 10 AWG contacts | Base | $7 | $14 |
| Kart-side kill board: XIAO, 74LVC1G125 buffer, 5KP51A TVS (guess, not looked up) | Base | $10 | $20 |
| INA228 current sensor ($15 to $20) + 50 A / 75 mV shunt (about $10, guess) | Base | $25 | $30 |
| EMT bumper | Base | $5 | $10 |
| Mechanical backup brake: pedal, springs, 2 independent cables, scrub pads, 4 pad-arm contact switches (2 per arm, matched pairs picked from a 10-pack). Load cell not included. Low = school gives aluminum, steel offcuts and common bolts; high = school gives aluminum only | Base | $136 | $196 |
| **Base subtotal** | | **$706** | **$1,038** |
| Brake load cell (150 kg) + HX711 | Upgrade | $14 | $14 |
| Dashboard screen (MSP3525) | Upgrade | $15 | $20 |
| PETG and side pod plastic (build the side pods last) | Upgrade | $35 | $50 |
| **Upgrade subtotal** | | **$64** | **$84** |
| **Total (base + upgrade)** | | **$770** | **$1,122** |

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
| Shipping and tax (backup brake parts alone: about $30 to $45 shipping) | not yet priced |
| Custom step springs and step parts for the backup brake | not yet priced |
| Backup brake aluminum, if you have to buy it | several hundred dollars as small cut pieces; use offcuts |
| Optional: LED strip set | $15 to $20 |

## Does it come in under $400?
**No.** The base build is now **$706 to $1,038**. The older $330 to $499 left out the VESC controllers and most of the pack power path, and priced the backup brake at only $20 to $30. Those lines alone (controllers, power path, backup brake) come to $446 to $624.

To stay near the low end:
1. Get gusset and tray plate from shop offcuts (saves up to $40).
2. Get the backup brake's steel and common bolts from the school shop too (saves about $60).
3. Compare sellers for the VESCs, contactor, fuse block and disconnect (up to about $90 between the lowest and highest prices we found).
4. Re-price the tube and the casters before ordering.

Don't save money by leaving out the main fuse, disconnect, contactor, pre-charge, kill board or backup brake.
