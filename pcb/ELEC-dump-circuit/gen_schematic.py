#!/usr/bin/env python3
"""Generate ELEC-dump-circuit.kicad_sch + BOM.csv from the parts/nets table below.

One-shot generator (Dec 7, 2026). Every pin gets a short wire stub and a net label, so
connectivity is exact and ERC-checkable; the drawing is grouped by function, not routed.
Once Kevin edits the schematic in KiCad, the .kicad_sch is the source of truth and this
script must not be re-run over it.
Symbols come from the KiCad 10 stock libraries (Flatpak). Run: python3 gen_schematic.py
"""
import csv, glob, os, re, uuid

HERE = os.path.dirname(os.path.abspath(__file__))
NAME = "ELEC-dump-circuit"
SYMDIR = glob.glob("/var/lib/flatpak/runtime/org.kicad.KiCad.Library.Symbols/x86_64/stable/*/files/symbols")[0]
ROOT_UUID = "3f1d6a52-7c1e-4d0b-9a55-d0c0ffee0042"

# ---------- tiny s-expression parser ----------
def tokenize(s):
    return re.findall(r'\(|\)|"(?:[^"\\]|\\.)*"|[^\s()]+', s)

def parse(tokens):
    stack = [[]]
    for t in tokens:
        if t == "(":
            stack.append([])
        elif t == ")":
            x = stack.pop(); stack[-1].append(x)
        else:
            stack[-1].append(t)
    return stack[0]

def dump(x, ind=0):
    if not isinstance(x, list):
        return x
    if all(not isinstance(e, list) for e in x):
        return "(" + " ".join(x) + ")"
    head = []
    i = 0
    while i < len(x) and not isinstance(x[i], list):
        head.append(x[i]); i += 1
    s = "(" + " ".join(head)
    for e in x[i:]:
        s += "\n" + "\t" * (ind + 1) + (dump(e, ind + 1) if isinstance(e, list) else e)
    return s + "\n" + "\t" * ind + ")"

_libs = {}
def lib(name):
    if name == LOCAL_LIB:
        return local_symbols()
    if name not in _libs:
        with open(f"{SYMDIR}/{name}.kicad_sym") as f:
            tree = parse(tokenize(f.read()))[0]
        _libs[name] = {e[1].strip('"'): e for e in tree if isinstance(e, list) and e[0] == "symbol"}
    return _libs[name]

def flat_symbol(libname, sym):
    """Return a flattened copy of a library symbol (resolving 'extends')."""
    import copy
    syms = lib(libname)
    s = copy.deepcopy(syms[sym])
    ext = [e for e in s if isinstance(e, list) and e[0] == "extends"]
    if ext:
        parent = flat_symbol(libname, ext[0][1].strip('"'))
        pname = parent[1].strip('"')
        props = {e[1]: e for e in s if isinstance(e, list) and e[0] == "property"}
        new = [parent[0], s[1]]
        for e in parent[2:]:
            if isinstance(e, list) and e[0] == "property" and e[1] in props:
                new.append(props.pop(e[1]))
            elif isinstance(e, list) and e[0] == "symbol":
                e = copy.deepcopy(e)
                e[1] = e[1].replace(pname, sym, 1)
                new.append(e)
            else:
                new.append(e)
        for p in props.values():
            new.insert(-1, p)
        s = new
    return s

def pins_of(symtree):
    """{(unit, number): (x, y, angle)} ; unit 0 = common to all units."""
    res = {}
    for sub in symtree:
        if isinstance(sub, list) and sub[0] == "symbol":
            m = re.search(r"_(\d+)_(\d+)\"?$", sub[1])
            unit = int(m.group(1))
            for p in sub:
                if isinstance(p, list) and p[0] == "pin":
                    at = [q for q in p if isinstance(q, list) and q[0] == "at"][0]
                    num = [q for q in p if isinstance(q, list) and q[0] == "number"][0][1].strip('"')
                    res[(unit, num)] = (float(at[1]), float(at[2]), float(at[3]) if len(at) > 3 else 0.0)
    return res

U = lambda: str(uuid.uuid4())
def fmt(v): return ("%.3f" % v).rstrip("0").rstrip(".")

LOCAL_LIB = "ELEC-dump-circuit"
def local_symbols():
    """Project symbols (written to ELEC-dump-circuit.kicad_sym). LM4040LP-5_P1A = stock LM4040LP-5 plus
    TO-92 pin 1 (TI SNOS633 Table 4-1: 'Must float or connect to anode'), so pin 1 is wired to GND."""
    import copy
    t = flat_symbol("Reference_Voltage", "LM4040LP-5")
    t = copy.deepcopy(t)
    t[1] = '"LM4040LP-5_P1A"'
    for e in t:
        if isinstance(e, list) and e[0] == "symbol":
            e[1] = e[1].replace("LM4040LP-5", "LM4040LP-5_P1A")
            if e[1].endswith('_1_1"'):
                e.append(parse(tokenize('(pin passive line (at -1.27 -3.81 90) (length 2.54) '
                                        '(name "A*" (effects (font (size 1.27 1.27)))) '
                                        '(number "1" (effects (font (size 1.27 1.27)))))'))[0])
    return {"LM4040LP-5_P1A": t}

# ---------- design data ----------
# (ref, lib:symbol, value, footprint, {pin: net}, unit, bom-fields)
# bom fields: mpn, digikey, price_usd (qty-1, Dec 2026 search snapshot), note
P = []
def part(ref, sym, value, fp, pins, unit=1, mpn="", dk="", price="", note="", on_board=True, in_bom=True, dnp=False):
    P.append(dict(ref=ref, sym=sym, value=value, fp=fp, pins=pins, unit=unit, mpn=mpn, dk=dk,
                  price=price, note=note, on_board=on_board, in_bom=in_bom, dnp=dnp))

R0207 = "Resistor_THT:R_Axial_DIN0207_L6.3mm_D2.5mm_P10.16mm_Horizontal"
R0309 = "Resistor_THT:R_Axial_DIN0309_L9.0mm_D3.2mm_P12.70mm_Horizontal"
CDISC = "Capacitor_THT:C_Disc_D5.0mm_W2.5mm_P5.00mm"
CFILM = "Capacitor_THT:C_Rect_L7.2mm_W4.5mm_P5.00mm_FKS2_FKP2_MKS2_MKP2"
CFILM100 = "Capacitor_THT:C_Rect_L7.2mm_W5.5mm_P5.00mm_FKS2_FKP2_MKS2_MKP2"
TO92 = "Package_TO_SOT_THT:TO-92_Inline"
DIP8 = "Package_DIP:DIP-8_W7.62mm"
LUG = "MountingHole:MountingHole_4.3mm_M4_ISO7380_Pad_TopBottom"
TP = "TestPoint:TestPoint_Keystone_5000-5004_Miniature"
D35 = "Diode_THT:D_DO-35_SOD27_P7.62mm_Horizontal"
D41 = "Diode_THT:D_DO-41_SOD81_P10.16mm_Horizontal"
D201 = "Diode_THT:D_DO-201AD_P15.24mm_Horizontal"

blocks = []   # (title, [refs])
def block(title, refs): blocks.append((title, refs))

# --- 1. Power path (heatsink) ---
part("J1", "Connector_Generic:Conn_01x01", "BUS+ (M4 lug)", LUG, {"1": "+BUS"}, mpn="M4 ring lug, 12 AWG", note="board-side bus +, after shunt")
part("J2", "Connector_Generic:Conn_01x01", "BUS- (M4 lug)", LUG, {"1": "GND"}, mpn="M4 ring lug, 12 AWG", note="board-side bus -")
part("J3", "Connector_Generic:Conn_01x01", "RLOAD+ (M4 lug)", LUG, {"1": "+BUS"}, mpn="M4 ring lug, 12 AWG", note="to RL1/RL2 top end")
part("J4", "Connector_Generic:Conn_01x01", "RLOAD- (M4 lug)", LUG, {"1": "SW_D"}, mpn="M4 ring lug, 12 AWG", note="to RL1/RL2 bottom end")
part("RL1", "Device:R", "3R 100W", "", {"1": "+BUS", "2": "SW_D"}, mpn="HSC1003R0J", dk="A103830-ND", price="17.98",
     note="OFF-BOARD: aluminum housed, on heatsink plate in cage", on_board=False)
part("RL2", "Device:R", "3R 100W", "", {"1": "+BUS", "2": "SW_D"}, mpn="HSC1003R0J", dk="A103830-ND", price="17.98",
     note="OFF-BOARD: in parallel with RL1 (1.5 ohm total)", on_board=False)
part("Q1", "Transistor_FET:Q_NMOS_GDS", "IRFP4110 (DUMP SW)", "Package_TO_SOT_THT:TO-247-3_Vertical",
     {"1": "G_SW", "2": "SW_D", "3": "MID"}, mpn="IRFP4110PBFXKMA1", dk="448-IRFP4110PBFXKMA1-ND", price="4.00",
     note="100V 180A 4.5mOhm; heatsink + TO-247 insulator (tab = SW_D)")
part("Q2", "Transistor_FET:Q_NMOS_GDS", "IRFP4110 (DUMP EN)", "Package_TO_SOT_THT:TO-247-3_Vertical",
     {"1": "G_EN", "2": "MID", "3": "GND"}, mpn="IRFP4110PBFXKMA1", dk="448-IRFP4110PBFXKMA1-ND", price="4.00",
     note="normally ON; heatsink + TO-247 insulator (tab = MID)")
part("D1", "Device:D_Schottky_Dual_CommonCathode_AKA_Parallel", "MBRF20100CTG", "Package_TO_SOT_THT:TO-220F-3_Vertical",
     {"1": "SW_D", "2": "+BUS", "3": "SW_D"}, mpn="MBRF20100CTG", dk="MBRF20100CTGOS-ND", price="1.60",
     note="freewheel across RL; isolated FullPak, both anodes used; on heatsink")
part("D2", "Device:D_Zener", "1.5KE68A", D201, {"1": "SW_D", "2": "GND"}, mpn="1.5KE68A (Littelfuse)", dk="1.5KE68ALFCT-ND", price="0.90",
     note="TVS 58V standoff, clamps drain spikes; at Q1 drain")
part("R1", "Device:R", "10k 1/2W", R0309, {"1": "MID", "2": "GND"}, mpn="MFR-50FRF52-10K", dk="13-MFR-50FRF52-10KCT-ND", price="0.10",
     note="holds MID at 0 V when Q2 is off")
part("C1", "Device:C_Polarized", "220u 63V", "Capacitor_THT:CP_Radial_D10.0mm_P5.00mm", {"1": "+BUS", "2": "GND"},
     mpn="EEU-FR1J221L", dk="P10734-ND", price="1.30", note="local bulk, at Q1/Q2")
part("C2", "Device:C", "1u 100V film", CFILM100, {"1": "+BUS", "2": "GND"}, mpn="R82EC4100DQ70J", dk="399-R82EC4100DQ70J-ND", price="0.90",
     note="local HF decoupling, at Q1/Q2")
part("C3", "Device:C", "1u 100V film", CFILM100, {"1": "+BUS", "2": "GND"}, mpn="R82EC4100DQ70J", dk="399-R82EC4100DQ70J-ND", price="0.90",
     note="local HF decoupling, at Q1/Q2")
block("1. POWER PATH  (+BUS -> RL1||RL2 -> Q1 dump switch -> Q2 dump enable -> GND)", ["J1","J2","J3","J4","RL1","RL2","Q1","Q2","D1","D2","R1","C1","C2","C3"])

# --- 2. Supply ---
part("R2", "Device:R", "47R 1/2W fusible", R0207, {"1": "+BUS", "2": "VIN_F"}, mpn="NFR25H0004709JA500", dk="NFR25H0004709JA500-ND", price="0.45",
     note="fusible: opens if the control supply shorts")
part("D3", "Diode:1N4007", "1N4007", D41, {"1": "VIN_REG", "2": "VIN_F"}, mpn="1N4007-T", dk="1N4007DICT-ND", price="0.15",
     note="reverse protection for control supply")
part("C4", "Device:C", "100n 100V", CDISC, {"1": "VIN_REG", "2": "GND"}, mpn="FG28X7R2A104KRT06", dk="445-173587-1-ND", price="0.35")
part("U1", "Regulator_Linear:LM317_TO-220", "TL783CKCSE3", "Package_TO_SOT_THT:TO-220-3_Vertical",
     {"1": "ADJ", "2": "+12V", "3": "VIN_REG"}, mpn="TL783CKCSE3", dk="296-20687-5-ND", price="3.14",
     note="125 V input regulator; pins ADJ-OUT-IN like LM317; tab = OUT, clip heatsink")
part("R3", "Device:R", "82R", R0207, {"1": "+12V", "2": "ADJ"}, mpn="MFR-25FBF52-82R", dk="13-MFR-25FBF52-82RCT-ND", price="0.10",
     note="15.5 mA = TL783 minimum load")
part("R4", "Device:R", "680R", R0207, {"1": "ADJ", "2": "GND"}, mpn="MFR-25FBF52-680R", dk="13-MFR-25FBF52-680RCT-ND", price="0.10",
     note="Vcc = 1.27 x (1 + 680/82) = 11.8 V")
part("C5", "Device:C_Polarized", "10u 25V", "Capacitor_THT:CP_Radial_D5.0mm_P2.00mm", {"1": "+12V", "2": "GND"},
     mpn="EEU-FR1E100", dk="P10372-ND", price="0.30")
part("C6", "Device:C", "100n", CDISC, {"1": "+12V", "2": "GND"}, mpn="FG28X7R1H104KNT06", dk="445-173263-1-ND", price="0.25")
part("D4", "Device:D_Zener", "1.5KE16A", D201, {"1": "+12V", "2": "GND"}, mpn="1.5KE16A (Littelfuse)", dk="1.5KE16ACT-ND", price="0.90",
     note="Vcc clamp; fails short = control dead = both FETs OFF")
part("D5", "Device:LED", "GRN PWR", "LED_THT:LED_D5.0mm", {"1": "PWR_LED", "2": "+12V"}, mpn="WP7113GD", dk="", price="0.30",
     note="dump circuit powered; pre-ride check")
part("R5", "Device:R", "4.7k", R0207, {"1": "PWR_LED", "2": "GND"}, mpn="MFR-25FBF52-4K7", dk="13-MFR-25FBF52-4K7CT-ND", price="0.10")
part("R6", "Device:R", "3.3k", R0207, {"1": "+12V", "2": "VREF"}, mpn="MFR-25FBF52-3K3", dk="13-MFR-25FBF52-3K3CT-ND", price="0.10",
     note="LM4040 bias 2.1 mA at 11.8 V")
part("U2", "ELEC-dump-circuit:LM4040LP-5_P1A", "LM4040AIZ-5.0", TO92, {"1": "GND", "2": "VREF", "3": "GND"}, mpn="LM4040AIZ-5.0/NOPB",
     dk="LM4040AIZ-5.0/NOPB-ND", price="1.70", note="5.000 V +/-0.1 %, 100 ppm/C max; TO-92 2 = K, 3 = A, 1 tied to A (TI SNOS633); figure is BOTTOM view")
part("C7", "Device:C", "100n", CDISC, {"1": "VREF", "2": "GND"}, mpn="FG28X7R1H104KNT06", dk="445-173263-1-ND", price="0.25")
block("2. CONTROL SUPPLY (bus-powered, works with ESP32 dead) + 5.000 V REFERENCE", ["R2","D3","C4","U1","R3","R4","C5","C6","D4","D5","R5","R6","U2","C7"])

# --- 3. OV comparator + UVLO ---
part("R7", "Device:R", "75k 0.1%", R0207, {"1": "+BUS", "2": "SENSE"}, mpn="MFP-25BRD52-75K", dk="13-MFP-25BRD52-75KCT-ND", price="0.61",
     note="0.1 % 25 ppm; OFF = 5 x (1 + 75/10) = 42.50 V")
part("R8", "Device:R", "10k 0.1%", R0207, {"1": "SENSE", "2": "GND"}, mpn="MFP-25BRD52-10K", dk="13-MFP-25BRD52-10KCT-ND", price="0.61",
     note="0.1 % 25 ppm")
part("R9", "Device:R", "374k 0.1%", R0207, {"1": "DUMP_CMD", "2": "SENSE"}, mpn="MFP-25BRD52-374K", dk="13-MFP-25BRD52-374KCT-ND", price="0.61",
     note="hysteresis: ON = 43.50 V")
part("C8", "Device:C", "1n C0G", CDISC, {"1": "SENSE", "2": "GND"}, mpn="K102J15C0GF5TL2", dk="BC1006CT-ND", price="0.30",
     note="tau 8.6 us, rejects switching spikes")
part("R10", "Device:R", "91k", R0207, {"1": "SENSE", "2": "BENCH"}, mpn="MFR-25FBF52-91K", dk="13-MFR-25FBF52-91KCT-ND", price="0.10",
     note="BENCH ONLY via JP1: thresholds 26.2 / 25.6 V")
part("JP1", "Connector_Generic:Conn_01x02", "BENCH (open = ride)", "Connector_PinHeader_2.54mm:PinHeader_1x02_P2.54mm_Vertical",
     {"1": "BENCH", "2": "+BUS"}, mpn="PREC002SAAN-RC + shunt", dk="S1011EC-02-ND", price="0.15",
     note="NO SHUNT FOR RIDING. Forgotten shunt = dumps the pack and latches (visible)")
part("SW1", "Switch:SW_Push", "TEST", "Button_Switch_THT:SW_PUSH_6mm", {"1": "+12V", "2": "TEST_R"}, mpn="1825910-6", dk="450-1650-ND", price="0.20",
     note="pre-ride test: press = dump ON; hold > 3 s = latch")
part("R11", "Device:R", "4.7k", R0207, {"1": "TEST_R", "2": "SENSE"}, mpn="MFR-25FBF52-4K7", dk="13-MFR-25FBF52-4K7CT-ND", price="0.10")
part("U3", "Comparator:LM2903", "LM2903P", DIP8, {"3": "SENSE", "2": "VREF", "1": "DUMP_CMD"}, unit=1,
     mpn="LM2903P", dk="296-6601-5-ND", price="0.35", note="A = overvoltage comparator, open collector")
part("U3", "Comparator:LM2903", "LM2903P", DIP8, {"5": "UV_REF", "6": "UV_SENSE", "7": "UV"}, unit=2)
part("U3", "Comparator:LM2903", "LM2903P", DIP8, {"8": "+12V", "4": "GND"}, unit=3)
part("R12", "Device:R", "10k", R0207, {"1": "VREF", "2": "DUMP_CMD"}, mpn="MFR-25FBF52-10K", dk="13-MFR-25FBF52-10KCT-ND", price="0.10",
     note="pull-up to VREF so OFF threshold is set by VREF only")
part("C9", "Device:C", "100n", CDISC, {"1": "+12V", "2": "GND"}, mpn="FG28X7R1H104KNT06", dk="445-173263-1-ND", price="0.25", note="U3 decoupling")
part("R13", "Device:R", "10.0k", R0207, {"1": "+12V", "2": "UV_SENSE"}, mpn="MFR-25FBF52-10K", dk="13-MFR-25FBF52-10KCT-ND", price="0.10")
part("R14", "Device:R", "10.0k", R0207, {"1": "UV_SENSE", "2": "GND"}, mpn="MFR-25FBF52-10K", dk="13-MFR-25FBF52-10KCT-ND", price="0.10")
part("R15", "Device:R", "100k", R0207, {"1": "VREF", "2": "UV_REF"}, mpn="MFR-25FBF52-100K", dk="13-MFR-25FBF52-100KCT-ND", price="0.10")
part("R16", "Device:R", "2.0M", R0207, {"1": "UV", "2": "UV_REF"}, mpn="MFR-25FBF52-2M", dk="13-MFR-25FBF52-2MCT-ND", price="0.10",
     note="UVLO: release 10.5 V, trip 9.5 V")
part("R17", "Device:R", "10k", R0207, {"1": "+12V", "2": "UV"}, mpn="MFR-25FBF52-10K", dk="13-MFR-25FBF52-10KCT-ND", price="0.10")
part("Q3", "Transistor_FET:2N7000", "2N7000", TO92, {"1": "GND", "2": "UV", "3": "DUMP_CMD"}, mpn="2N7000", dk="2N7000FS-ND", price="0.40",
     note="UV -> dump command forced OFF")
part("Q4", "Transistor_FET:2N7000", "2N7000", TO92, {"1": "GND", "2": "UV", "3": "G_EN"}, mpn="2N7000", dk="2N7000FS-ND", price="0.40",
     note="UV -> enable FET forced OFF")
block("3. OVERVOLTAGE COMPARATOR (ON 43.50 V / OFF 42.50 V) + UVLO (Vcc < 9.5 V = everything OFF)",
      ["R7","R8","R9","C8","R10","JP1","SW1","R11","U3","R12","C9","R13","R14","R15","R16","R17","Q3","Q4"])

# --- 4. Gate driver ---
part("U4", "Driver_FET:TC4422", "TC4422VPA", DIP8, {"1": "+12V", "8": "+12V", "2": "DUMP_CMD", "3": None, "4": "GND", "5": "GND", "6": "DRV_SW", "7": "DRV_SW"},
     mpn="TC4422VPA", dk="TC4422VPA-ND", price="4.60", note="9 A low-side driver, non-inverting")
part("C10", "Device:C_Polarized", "10u 25V", "Capacitor_THT:CP_Radial_D5.0mm_P2.00mm", {"1": "+12V", "2": "GND"}, mpn="EEU-FR1E100", dk="P10372-ND", price="0.30")
part("C11", "Device:C", "1u 50V", "Capacitor_THT:C_Disc_D7.5mm_W5.0mm_P5.00mm", {"1": "+12V", "2": "GND"}, mpn="FG28X7R1H105KRT06", dk="445-173276-1-ND", price="0.40",
     note="right at U4 pins 1/8 - 4/5")
part("R18", "Device:R", "22R", R0207, {"1": "DRV_SW", "2": "G_SW"}, mpn="MFR-25FBF52-22R", dk="13-MFR-25FBF52-22RCT-ND", price="0.10",
     note="sets ~0.2 us edges (< 1 us)")
part("R19", "Device:R", "10k", R0207, {"1": "G_SW", "2": "MID"}, mpn="MFR-25FBF52-10K", dk="13-MFR-25FBF52-10KCT-ND", price="0.10",
     note="Q1 gate-source pull-down")
block("4. GATE DRIVER (Q1)", ["U4","C10","C11","R18","R19"])

# --- 5. Flow detect + 3 s latch ---
part("R20", "Device:R", "100k", R0207, {"1": "SW_D", "2": "FLOW_B"}, mpn="MFR-25FBF52-100K", dk="13-MFR-25FBF52-100KCT-ND", price="0.10")
part("R21", "Device:R", "10k", R0207, {"1": "FLOW_B", "2": "GND"}, mpn="MFR-25FBF52-10K", dk="13-MFR-25FBF52-10KCT-ND", price="0.10")
part("Q5", "Transistor_BJT:2N3904", "2N3904", TO92, {"1": "GND", "2": "FLOW_B", "3": "FLOW"}, mpn="2N3904BU", dk="2N3904FS-ND", price="0.20",
     note="SW_D high (no current) -> FLOW low; SW_D low (current flowing) -> FLOW high")
part("R22", "Device:R", "10k", R0207, {"1": "+12V", "2": "FLOW"}, mpn="MFR-25FBF52-10K", dk="13-MFR-25FBF52-10KCT-ND", price="0.10")
part("D10", "Diode:1N4148", "1N4148", D35, {"1": "CHG", "2": "FLOW"}, mpn="1N4148", dk="1N4148FS-ND", price="0.10",
     note="timer CHARGE steering (FLOW high)")
part("R23", "Device:R", "649k", R0207, {"1": "CHG", "2": "TIMER"}, mpn="MFR-25FBF52-649K", dk="13-MFR-25FBF52-649KCT-ND", price="0.10",
     note="charge: tau_c 3.05 s -> 100 % dump trips 3.5 s (SPEC 6)")
part("R31", "Device:R", "8.06M", R0207, {"1": "TIMER", "2": "DIS_M"}, mpn="RNF14FTD8M06 (or 1 % 8.06M)", dk="RNF14FTD8M06CT-ND", price="0.10",
     note="discharge (cooling) half 1: R_D = 16.1M, tau_d 76 s")
part("R32", "Device:R", "8.06M", R0207, {"1": "DIS_M", "2": "DIS_D"}, mpn="RNF14FTD8M06 (or 1 % 8.06M)", dk="RNF14FTD8M06CT-ND", price="0.10",
     note="discharge half 2; continuous > 100 W (2 x 50 W no-heatsink) trips")
part("D11", "Diode:1N4148", "1N4148", D35, {"1": "FLOW", "2": "DIS_D"}, mpn="1N4148", dk="1N4148FS-ND", price="0.10",
     note="timer DISCHARGE steering (FLOW low)")
part("C12", "Device:C", "4.7u 5% film 63V", "Capacitor_THT:C_Rect_L18.0mm_W11.0mm_P15.00mm_FKS3_FKP3", {"1": "TIMER", "2": "GND"},
     mpn="R60DN44705030J", dk="399-11494-ND", price="1.50", note="timer C; check lead pitch in the KEMET R60 datasheet")
part("D6", "Diode:1N4148", "1N4148", D35, {"1": "+12V", "2": "TIMER"}, mpn="1N4148", dk="1N4148FS-ND", price="0.10",
     note="empties C12 when power is removed")
part("U5", "Timer:TLC555xP", "TLC555IP", DIP8, {"1": "GND", "2": "TRIG", "3": "EN_CMD", "4": "+12V", "5": "CV", "6": "TIMER", "7": "LATCH_N", "8": "+12V"},
     mpn="TLC555IP", dk="296-1857-5-ND", price="0.93", note="CMOS 555 used as set/reset latch")
part("R24", "Device:R", "100k", R0207, {"1": "+12V", "2": "TRIG"}, mpn="MFR-25FBF52-100K", dk="13-MFR-25FBF52-100KCT-ND", price="0.10")
part("C13", "Device:C", "1u 5% film", CFILM, {"1": "TRIG", "2": "GND"}, mpn="R82DC4100DQ60J", dk="399-R82DC4100DQ60JCT-ND", price="0.70",
     note="power-on SET pulse (~40 ms)")
part("D7", "Diode:1N4148", "1N4148", D35, {"1": "+12V", "2": "TRIG"}, mpn="1N4148", dk="1N4148FS-ND", price="0.10")
part("C14", "Device:C", "10n", CDISC, {"1": "CV", "2": "GND"}, mpn="FG28X7R1H103KNT06", dk="445-173252-1-ND", price="0.25")
part("C15", "Device:C", "100n", CDISC, {"1": "+12V", "2": "GND"}, mpn="FG28X7R1H104KNT06", dk="445-173263-1-ND", price="0.25", note="U5 decoupling")
part("R25", "Device:R", "470R", R0207, {"1": "EN_CMD", "2": "G_EN"}, mpn="MFR-25FBF52-470R", dk="13-MFR-25FBF52-470RCT-ND", price="0.10")
part("R26", "Device:R", "10k", R0207, {"1": "G_EN", "2": "GND"}, mpn="MFR-25FBF52-10K", dk="13-MFR-25FBF52-10KCT-ND", price="0.10",
     note="Q2 gate pull-down")
block("5. CURRENT-FLOW DETECT + THERMAL-MODEL LATCH (fast heat / slow cool; Q2 OFF until power cycle)", ["R20","R21","Q5","R22","D10","R23","R31","R32","D11","C12","D6","U5","R24","C13","D7","C14","C15","R25","R26"])

# --- 6. Indicators + optional status ---
part("Q6", "Transistor_FET:2N7000", "2N7000", TO92, {"1": "GND", "2": "FLOW", "3": "ACT_N"}, mpn="2N7000", dk="2N7000FS-ND", price="0.40")
part("R27", "Device:R", "1.8k", R0207, {"1": "+12V", "2": "ACT_LED"}, mpn="MFR-25FBF52-1K8", dk="13-MFR-25FBF52-1K8CT-ND", price="0.10")
part("D8", "Device:LED", "YEL DUMP", "LED_THT:LED_D5.0mm", {"2": "ACT_LED", "1": "ACT_K"}, mpn="WP7113YD", dk="", price="0.30",
     note="lit = current is flowing in RL")
part("U6", "Isolator:PC817", "PC817 (optional)", "Package_DIP:DIP-4_W7.62mm", {"1": "ACT_K", "2": "ACT_N", "3": "ESP_GND", "4": "DUMP_ACTIVE"},
     mpn="PC817X2NSZ9F", dk="PC817X2NSZ9F-ND", price="0.29", note="OPTIONAL: DUMP_ACTIVE to ESP32 (active low)")
part("R28", "Device:R", "0R (only if U6 not fitted)", R0207, {"1": "ACT_K", "2": "ACT_N"}, mpn="wire link", note="fit ONLY when U6 is not fitted", dnp=True)
part("R29", "Device:R", "1.8k", R0207, {"1": "+12V", "2": "LAT_LED"}, mpn="MFR-25FBF52-1K8", dk="13-MFR-25FBF52-1K8CT-ND", price="0.10")
part("D9", "Device:LED", "RED LATCHED", "LED_THT:LED_D5.0mm", {"2": "LAT_LED", "1": "LAT_K"}, mpn="WP7113ID", dk="", price="0.30",
     note="lit = enable FET latched OFF: dump disabled until power cycle")
part("U7", "Isolator:PC817", "PC817 (optional)", "Package_DIP:DIP-4_W7.62mm", {"1": "LAT_K", "2": "LATCH_N", "3": "ESP_GND", "4": "DUMP_LATCHED"},
     mpn="PC817X2NSZ9F", dk="PC817X2NSZ9F-ND", price="0.29", note="OPTIONAL: DUMP_LATCHED to ESP32 (active low)")
part("R30", "Device:R", "0R (only if U7 not fitted)", R0207, {"1": "LAT_K", "2": "LATCH_N"}, mpn="wire link", note="fit ONLY when U7 is not fitted", dnp=True)
part("J5", "Connector_Generic:Conn_01x03", "STATUS (optional)", "Connector_JST:JST_XH_B3B-XH-A_1x03_P2.50mm_Vertical",
     {"1": "DUMP_ACTIVE", "2": "DUMP_LATCHED", "3": "ESP_GND"}, mpn="B3B-XH-A", dk="455-2248-ND", price="0.20",
     note="OPTIONAL: to ESP32 (no free GPIO yet); pull-ups to 3V3 on the ESP32 side")
block("6. INDICATORS + OPTIONAL OPTO STATUS (ESP32 side isolated: ESP_GND)", ["Q6","R27","D8","U6","R28","R29","D9","U7","R30","J5"])

# --- 7. Test points + flags ---
tps = [("TP1","+BUS"),("TP2","GND"),("TP3","SENSE"),("TP4","VREF"),("TP5","G_SW"),("TP6","G_EN"),("TP7","SW_D"),
       ("TP8","FLOW"),("TP9","TIMER"),("TP10","+12V"),("TP11","DUMP_CMD"),("TP12","GND"),("TP13","UV")]
for r, n in tps:
    part(r, "Connector:TestPoint", n, TP, {"1": n}, mpn="5000 (red) / 5001 (GND, black)",
         dk="36-5001-ND" if n == "GND" else "36-5000-ND", price="0.27")
for i, n in enumerate(["+BUS", "GND", "VIN_REG", "VREF", "ESP_GND"]):
    part(f"#FLG0{i+1}", "power:PWR_FLAG", "PWR_FLAG", "", {"1": n}, on_board=False, in_bom=False)
block("7. TEST POINTS (scope: TP2/TP12 = GND)", [r for r, _ in tps] + [f"#FLG0{i+1}" for i in range(5)])

# ---------- schematic emit ----------
used = {}   # lib_id -> flattened tree
for p in P:
    libname, sym = p["sym"].split(":")
    if p["sym"] not in used:
        t = flat_symbol(libname, sym)
        t[1] = '"%s"' % p["sym"]
        used[p["sym"]] = t
    p["pinpos"] = pins_of(used[p["sym"]])

out = []
W = out.append
W('(kicad_sch\n\t(version 20260306)\n\t(generator "eeschema")\n\t(generator_version "10.0")')
W(f'\t(uuid "{ROOT_UUID}")\n\t(paper "A1")')
W('\t(title_block (title "ELEC-dump-circuit: regen dump (brake chopper), 43.5 V ON / 42.5 V OFF, 3 s latch") (date "2026-12-07") (rev "A") (company "Reboot Engineering") (comment 1 "SAFETY-CRITICAL. Read SPEC.md. Generated by gen_schematic.py; nets by label.") (comment 2 "Not reviewed on hardware yet. JP1 BENCH must be open for riding."))')
W("(lib_symbols")
for t in used.values():
    W(dump(t, 1))
W(")")

def label(net, x, y, ang):
    just = {0: "left bottom", 180: "right bottom", 90: "left bottom", 270: "right bottom"}[ang]
    W(f'(label "{net}" (at {fmt(x)} {fmt(y)} {ang}) (effects (font (size 1.27 1.27)) (justify {just})) (uuid "{U()}"))')

def text(s, x, y, size=1.27, bold=False):
    b = " (bold yes)" if bold else ""
    s = s.replace('"', "'").replace("\n", "\\n")
    W(f'(text "{s}" (exclude_from_sim no) (at {fmt(x)} {fmt(y)} 0) (effects (font (size {size} {size}){b}) (justify left bottom)) (uuid "{U()}"))')

pwr_n = 0
def place(p, x, y):
    g = 2.54
    x, y = round(x / g) * g, round(y / g) * g
    is_flag = p["ref"].startswith("#")
    W(f'(symbol (lib_id "{p["sym"]}") (at {fmt(x)} {fmt(y)} 0) (unit {p["unit"]}) (exclude_from_sim no) '
      f'(in_bom {"yes" if p["in_bom"] else "no"}) (on_board {"yes" if p["on_board"] else "no"}) (dnp {"yes" if p["dnp"] else "no"}) (uuid "{U()}")')
    hide = " (hide yes)" if is_flag else ""
    W(f'(property "Reference" "{p["ref"]}" (at {fmt(x+3)} {fmt(y-6)} 0) (effects (font (size 1.27 1.27)) (justify left){hide}))')
    W(f'(property "Value" "{p["value"]}" (at {fmt(x+3)} {fmt(y+7.5)} 0) (effects (font (size 1.0 1.0)) (justify left)))')
    W(f'(property "Footprint" "{p["fp"]}" (at {fmt(x)} {fmt(y)} 0) (effects (font (size 1.27 1.27)) (hide yes)))')
    W(f'(property "Datasheet" "" (at {fmt(x)} {fmt(y)} 0) (effects (font (size 1.27 1.27)) (hide yes)))')
    W(f'(property "Description" "{p["note"]}" (at {fmt(x)} {fmt(y)} 0) (effects (font (size 1.27 1.27)) (hide yes)))')
    for k in ("mpn", "dk"):
        if p[k]:
            W(f'(property "{ {"mpn":"MPN","dk":"DigiKey"}[k] }" "{p[k]}" (at {fmt(x)} {fmt(y)} 0) (effects (font (size 1.27 1.27)) (hide yes)))')
    for (u, num) in sorted(p["pinpos"]):
        if u in (0, p["unit"]):
            W(f'(pin "{num}" (uuid "{U()}"))')
    W(f'(instances (project "{NAME}" (path "/{ROOT_UUID}" (reference "{p["ref"]}") (unit {p["unit"]}))))\n)')
    # pin stubs + labels
    for (u, num), (px, py, pa) in p["pinpos"].items():
        if u not in (0, p["unit"]):
            continue
        if num not in p["pins"]:
            raise SystemExit(f"{p['ref']} pin {num} has no net (use None for no-connect)")
        wx, wy = x + px, y - py
        net = p["pins"][num]
        if net is None:
            W(f'(no_connect (at {fmt(wx)} {fmt(wy)}) (uuid "{U()}"))'); continue
        # outward = opposite of pin angle (pin angle points from tip toward body)
        d = {0: (-1, 0), 180: (1, 0), 90: (0, 1), 270: (0, -1)}[int(pa) % 360]
        L = 2.54
        ex, ey = wx + d[0] * L, wy + d[1] * L
        W(f'(wire (pts (xy {fmt(wx)} {fmt(wy)}) (xy {fmt(ex)} {fmt(ey)})) (stroke (width 0) (type default)) (uuid "{U()}"))')
        ang = {(-1, 0): 180, (1, 0): 0, (0, 1): 270, (0, -1): 90}[d]
        label(net, ex, ey, ang)
    # check every net pin listed exists
    for num in p["pins"]:
        if not any(n == num and u in (0, p["unit"]) for (u, n) in p["pinpos"]):
            raise SystemExit(f"{p['ref']} unit {p['unit']}: pin {num} not in symbol")

byref = {}
for p in P:
    byref.setdefault(p["ref"], []).append(p)

text("ELEC-dump-circuit  -  regen dump / brake chopper for the 12S LiFePO4 board-side bus (Reboot Kart)", 20, 18, 2.5, True)
text("Dump ON when BUS > 43.50 V, OFF below 42.50 V (LM4040 5.000 V ref, 0.1 % divider). Q1 switches 2 x 3R 100W in parallel (1.5 ohm, 29 A at 43.5 V).\n"
     "Q2 (normally ON) opens and LATCHES when the RL heat model trips (3.5 s at 100 %, continuous > 100 W) (shorted Q1, stuck comparator, overfull pack). Reset = power cycle.\n"
     "UVLO: Vcc < 9.5 V forces Q1 and Q2 OFF. All logic powered from the bus through TL783. See SPEC.md for math, failure modes and the bench test.", 20, 30, 1.5)
y = 48
CH = 30
for title, refs in blocks:
    text(title, 20, y, 2.0, True)
    y += 12
    x = 20
    for r in refs:
        for p in byref[r]:
            pp = [v for (u, n), v in p["pinpos"].items() if u in (0, p["unit"])]
            left = max([-px for px, py, pa in pp] + [0]) + 16
            right = max([px for px, py, pa in pp] + [0]) + 22
            if x + left + right > 820:
                x = 20; y += CH
            place(p, x + left, y + 8)
            x += left + right
    y += CH + 4
W('\t(sheet_instances\n\t\t(path "/"\n\t\t\t(page "1")\n\t\t)\n\t)\n\t(embedded_fonts no)\n)')
if y > 575:
    raise SystemExit(f"layout overflows A1 (y={y})")
with open(os.path.join(HERE, LOCAL_LIB + ".kicad_sym"), "w") as f:
    f.write('(kicad_symbol_lib\n\t(version 20251024)\n\t(generator "gen_schematic.py")\n')
    for t in local_symbols().values():
        f.write("\t" + dump(t, 1) + "\n")
    f.write(")\n")
with open(os.path.join(HERE, "sym-lib-table"), "w") as f:
    f.write('(sym_lib_table\n\t(version 7)\n\t(lib (name "%s") (type "KiCad") (uri "${KIPRJMOD}/%s.kicad_sym") (options "") (descr "project symbols"))\n)\n' % (LOCAL_LIB, LOCAL_LIB))
with open(os.path.join(HERE, NAME + ".kicad_sch"), "w") as f:
    f.write("\n".join(out) + "\n")

# ---------- BOM ----------
# DigiKey PNs seen on a DigiKey listing in the Dec 7 2026 search; all others follow DigiKey's
# usual pattern or are blank and must be checked in the cart before ordering.
SEEN = {"IRFP4110PBFXKMA1", "TL783CKCSE3", "LM2903P", "TC4422VPA", "HSC1003R0J", "MBRF20100CTG",
        "1.5KE16A (Littelfuse)", "MFP-25BRD52-75K", "R82DC4100DQ60J", "R60DN44705030J", "36-5000-ND", "36-5001-ND"}
MECH = [  # (qty, item, mpn, digikey, unit_usd, note)
    (1, "Heatsink for Q1, Q2, D1", "extrusion >= 100x60x25 mm, <= 2.5 C/W", "", "12.00", "choose on DigiKey (Heat Sinks, board-level/extrusion); drill M3 x3"),
    (2, "TO-247 insulator pad", "SP400-0.007-00-104 (Bergquist)", "", "1.50", "Q1 tab = SW_D, Q2 tab = MID: must be insulated from the heatsink"),
    (2, "Shoulder washer, M3/#4 nylon, TO-247", "Bivar SW-187-145 or equal", "", "0.30", "plus M3 screw/nut/washer each"),
    (1, "TO-220 clip-on heatsink for U1", "~20-25 C/W clip-on", "", "1.00", "U1 tab = +12V: heatsink must not touch anything else"),
    (4, "Ring terminal M4, 12 AWG", "", "", "0.40", "J1-J4"),
    (4, "M4 screw + nut + lock washer", "", "", "0.30", "J1-J4"),
    (1, "Resistor heatsink plate + vented metal cage", "Al plate ~300x200x3 mm (separate, not the battery tray) + thermal compound", "", "15.00", "RL1/RL2 mount here; timer slow end tuned to 2 x 50 W (SPEC 6)"),
    (2, "12 AWG silicone wire, red/black", "", "", "", "J1/J2 to bus (<= 30 cm, twisted), J3/J4 to RL (twisted)"),
]

rows = {}
for p in P:
    if not p["in_bom"] or p["ref"].startswith("#"):
        continue
    key = (p["value"], p["mpn"], p["dk"], p["dnp"])
    rows.setdefault(key, {"refs": [], "p": p})
    if p["ref"] not in rows[key]["refs"]:
        rows[key]["refs"].append(p["ref"])
def refkey(r):
    m = re.match(r"([A-Z]+)(\d+)", r); return (m.group(1), int(m.group(2)))
with open(os.path.join(HERE, "BOM.csv"), "w", newline="") as f:
    w = csv.writer(f)
    w.writerow(["Refs", "Qty", "Value", "MPN", "DigiKey PN", "PN check", "Unit USD (qty 1, Dec 2026)", "Ext USD", "Footprint", "Notes"])
    tot = 0.0
    for key, v in sorted(rows.items(), key=lambda kv: refkey(sorted(kv[1]["refs"], key=refkey)[0])):
        p = v["p"]; refs = sorted(v["refs"], key=refkey); q = len(refs)
        ext = q * float(p["price"]) if p["price"] and not p["dnp"] else 0.0
        tot += ext
        chk = "listing seen Dec 7" if (p["mpn"] in SEEN or p["dk"] in SEEN) else ("-" if p["dnp"] else "verify in cart")
        w.writerow([" ".join(refs), q, p["value"], p["mpn"], p["dk"], chk, p["price"], "%.2f" % ext if ext else "",
                    p["fp"].split(":")[-1], ("DNP. " if p["dnp"] else "") + p["note"]])
    w.writerow([]); w.writerow(["", "", "", "", "", "", "Electrical subtotal", "%.2f" % tot])
    mt = 0.0
    for q, item, mpn, dk, pr, note in MECH:
        ext = q * float(pr) if pr else 0.0; mt += ext
        w.writerow(["MECH", q, item, mpn, dk, "choose", pr, "%.2f" % ext if ext else "", "", note])
    w.writerow(["", "", "", "", "", "", "Mechanical estimate", "%.2f" % mt])
    w.writerow(["", "", "", "", "", "", "TOTAL (approx)", "%.2f" % (tot + mt)])
print("wrote", NAME + ".kicad_sch", "and BOM.csv; electrical subtotal $%.2f" % tot)
