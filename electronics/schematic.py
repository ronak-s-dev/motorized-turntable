"""Low-voltage perfboard schematic for the motorized turntable.

Regenerate:  pip install schemdraw matplotlib && python3 schematic.py
Writes schematic.svg and schematic.png next to this file.
Pin names are signal names, not physical pin order: match each module
by its silkscreen labels.
"""
from pathlib import Path

import schemdraw
import schemdraw.elements as elm

HERE = Path(__file__).resolve().parent
PWR = "#c0392b"   # 24 V
VSW = "#d35400"   # 24 V after E-stop
V5 = "#8e44ad"    # 5 V
V33 = "#2471a3"   # 3.3 V
GND = "#222222"
SIG = "#1e8449"
NOTE = "#555555"


def pin(name, side, anchor=None):
    return elm.IcPin(name=name, side=side, anchorname=anchor or name)


def stub(d, at, direction, label, color=SIG, length=1.0, loc="right"):
    """Short wire from a pin ending in a net label."""
    w = elm.Line().at(at).length(length).color(color)
    w = getattr(w, direction)()
    d += w
    d += elm.Label().at(w.end).label(label, loc=loc, fontsize=11, color=color)
    return w


def gnd(d, at, direction="down", length=0.6):
    w = getattr(elm.Line().at(at).length(length).color(GND), direction)()
    d += w
    d += elm.Ground().at(w.end).color(GND)


with schemdraw.Drawing(show=False) as d:
    d.config(fontsize=11, unit=2.5, lw=1.4)

    # ---------------- Mains block (NOT on perfboard) ----------------
    smps = elm.Ic(
        pins=[pin("L", "left"), pin("N", "left"), pin("PE", "left"),
              pin("-V", "right", "VM"), pin("+V", "right", "VP")],
        size=(3.2, 3.2),
        label="SMPS\nMaxicom M197\n24 V 5 A\n(23.8 V meas.)",
        lblsize=10,
    ).at((0, 0)).color(PWR)
    d += smps
    d += elm.Label().at((smps.L.x - 4.6, smps.L.y + 0.2)).label(
        "MAINS ZONE - not on perfboard\nC14 fused+switched inlet\n"
        "L/N/PE as already wired.\nInspect before use.",
        fontsize=9, color=PWR, halign="left")
    for a in ("L", "N", "PE"):
        d += elm.Line().at(getattr(smps, a)).left().length(0.8).color(PWR)
    d += elm.EncircleBox([smps], padx=5.6, pady=0.9).linestyle("--").color(PWR)

    # 24 V into perfboard via J1
    d += (j1p := elm.Dot(open=True).at((smps.VP.x + 1.6, smps.VP.y)).label("J1+", "top", fontsize=9))
    d += elm.Line().at(smps.VP).to(j1p.center).color(PWR)
    d += (j1m := elm.Dot(open=True).at((smps.VM.x + 1.6, smps.VM.y)).label("J1-", "bottom", fontsize=9))
    d += elm.Line().at(smps.VM).to(j1m.center).color(GND)
    gnd(d, j1m.center, "down", 0.6)

    # 24 V rail up and right
    d += (r1 := elm.Line().at(j1p.center).up().length(2.0).color(PWR))
    d += elm.Label().at(r1.center).label("+24V", loc="left", fontsize=11, color=PWR)
    d += (rail := elm.Line().at(r1.end).right().length(3.0).color(PWR))
    d += (tap := elm.Dot().at(rail.end).color(PWR))

    # ---------- Branch 1: buck 24->5 V (before E-stop, ESP32 stays alive) ----------
    buck = elm.Ic(
        pins=[pin("IN+", "left", "INP"), pin("IN-", "left", "INM"),
              pin("OUT+", "right", "OUTP"), pin("OUT-", "right", "OUTM")],
        size=(3.8, 2.0), label="BUCK\n24V->5V\n(set 4.9 V)", lblsize=10,
    ).at((tap.center[0] + 1.5, tap.center[1] - 3.2)).color(V5).anchor("INP")
    d += buck
    d += elm.Line().at(tap.center).to((tap.center[0], buck.INP.y)).color(PWR)
    d += elm.Line().at((tap.center[0], buck.INP.y)).to(buck.INP).color(PWR)
    gnd(d, buck.INM, "left", 0.8)
    stub(d, buck.OUTP, "right", "+5V", V5, 1.0)
    d += elm.Line().at(buck.OUTM).right().length(0.5).color(GND)
    gnd(d, (buck.OUTM.x + 0.5, buck.OUTM.y), "down", 1.0)

    # ---------- Branch 2: E-stop NC1 cuts motor 24 V ----------
    d += elm.Line().at(tap.center).right().length(1.6).color(PWR)
    d += elm.Dot(open=True).label("J2-1", "top", fontsize=9)
    d += (es := elm.Button(nc=True).right().length(2.6).color(PWR).label(
        "S1a  E-STOP NC #1\n(panel, latching)", "top", fontsize=10))
    d += elm.Dot(open=True).label("J2-2", "top", fontsize=9)
    d += (vsw := elm.Line().right().length(2.0).color(VSW))
    d += elm.Label().at(vsw.center).label("VM_SW", loc="bottom", fontsize=11, color=VSW)
    d += (vtap := elm.Dot().color(VSW))
    # Bulk cap
    d += elm.Line().at(vtap.center).right().length(1.8).color(VSW)
    d += (ctap := elm.Dot().color(VSW))
    d += (c1 := elm.Capacitor(polar=True).at(ctap.center).down().length(2.2).color(VSW).label(
        "C1 100uF\n>=35V elec.\nAT driver VM", "right", fontsize=10))
    d += elm.Ground().at(c1.end).color(GND)
    d += (vline := elm.Line().at(ctap.center).right().length(2.2).color(VSW))
    d += elm.Label().at(vline.end).label("-> TMC VM", loc="right", fontsize=11, color=VSW)

    # ---------------- ESP32 DevKit ----------------
    esp_x, esp_y = 2.0, -12.5
    esp = elm.Ic(
        pins=[
            pin("5V/VIN", "left", "VIN"), pin("GND", "left", "G1"),
            pin("3V3", "left", "V33"),
            pin("GPIO32", "right", "IO32"), pin("GPIO33", "right", "IO33"),
            pin("GPIO23", "right", "IO23"),
            pin("GPIO25", "right", "IO25"), pin("GPIO26", "right", "IO26"),
            pin("GPIO27", "right", "IO27"),
            pin("GPIO21 SDA", "right", "IO21"), pin("GPIO22 SCL", "right", "IO22"),
            pin("GPIO19*", "right", "IO19"),
        ],
        size=(6.0, 9.0), label="ESP32\nDevKit\n(socketed)", lblsize=12, pinspacing=0.75,
    ).theta(0).at((esp_x, esp_y))
    d += esp
    stub(d, esp.VIN, "left", "+5V", V5, 1.2, "left")
    gnd(d, esp.G1, "left", 1.2)
    stub(d, esp.V33, "left", "+3V3", V33, 1.2, "left")
    for a, net in [("IO32", "STEP"), ("IO33", "DIR"), ("IO23", "EN_N"),
                   ("IO25", "ENC_CLK"), ("IO26", "ENC_DT"), ("IO27", "ENC_SW"),
                   ("IO21", "SDA"), ("IO22", "SCL")]:
        stub(d, getattr(esp, a), "right", net, SIG, 1.2)
    stub(d, esp.IO19, "right", "ESTOP_SENSE", "#b7950b", 1.2)

    # ---------------- TMC2209 module ----------------
    tmc = elm.Ic(
        pins=[
            pin("VIO", "left"), pin("GND", "left", "GL"),
            pin("STEP", "left"), pin("DIR", "left"), pin("EN", "left"),
            pin("MS1", "left"), pin("MS2", "left"), pin("PDN_UART", "left", "PDN"),
            pin("VM", "right"), pin("GND", "right", "GR"),
            pin("M1A", "right"), pin("M1B", "right"),
            pin("M2A", "right"), pin("M2B", "right"),
        ],
        size=(5.0, 7.0), label="TMC2209\nmodule\n(socketed,\nheatsink)", lblsize=11,
        pinspacing=0.8,
    ).theta(0).at((esp_x + 16.0, esp_y + 0.8))
    d += tmc
    stub(d, tmc.VIO, "left", "+3V3", V33, 1.4, "left")
    gnd(d, tmc.GL, "left", 1.4)
    stub(d, tmc.STEP, "left", "STEP", SIG, 1.4, "left")
    stub(d, tmc.DIR, "left", "DIR", SIG, 1.4, "left")
    stub(d, tmc.EN, "left", "EN_N", SIG, 1.4, "left")
    # EN pull-up keeps driver OFF while ESP32 resets/boots (on EN_N net)
    rx, ry = tmc.VIO.x - 5.5, tmc.VIO.y - 1.6
    d += elm.Label().at((rx, ry)).label("EN_N", loc="top", fontsize=11, color=SIG)
    d += (r1 := elm.Resistor().at((rx, ry)).down().length(2.2).color(V33))
    d += elm.Label().at((rx + 0.6, r1.center[1])).label("R1 10k pull-up\n(driver off at boot)", halign="left", fontsize=10, color=V33)
    d += elm.Line().at(r1.end).down().length(0.01).color(V33)
    d += elm.Label().label("+3V3", loc="bottom", fontsize=10, color=V33)
    # MS1/MS2 -> GND (1/8 step) via jumpers, flagged
    for a, lab in [("MS1", "JP1"), ("MS2", "JP2")]:
        w = elm.Line().at(getattr(tmc, a)).left().length(1.4).color("#b7950b")
        d += w
        d += elm.Label().at(w.end).label(f"{lab} -> GND", loc="left", fontsize=10, color="#b7950b")
    w = elm.Line().at(tmc.PDN).left().length(0.8).color(NOTE)
    d += w
    d += elm.Label().at(w.end).label("NC (leave open)", loc="left", fontsize=10, color=NOTE)
    # power side
    stub(d, tmc.VM, "right", "VM_SW (after C1)", VSW, 1.2)
    gnd(d, tmc.GR, "right", 1.2)

    # Motor via screw terminal J3
    motor = elm.Ic(
        pins=[pin("Red", "left", "R"), pin("Blue", "left", "B"),
              pin("Yellow", "left", "Y"), pin("White", "left", "W")],
        size=(2.6, 3.6), label="", lblsize=9,
        pinspacing=0.8,
    ).theta(0).at((tmc.M1A.x + 4.5, tmc.M1A.y)).anchor("R")
    d += motor
    d += elm.Label().at((motor.R.x + 3.2, motor.R.y - 1.1)).label(
        "STEPPER MOONS\n16HY4401-02N\ncoil A R-B 7.8 ohm\ncoil B Y-W 7.7 ohm", fontsize=10, halign="left")
    for a, b in [("M1A", "R"), ("M1B", "B"), ("M2A", "Y"), ("M2B", "W")]:
        d += elm.Line().at(getattr(tmc, a)).to(getattr(motor, b)).color("#7f8c8d")
    d += elm.Label().at(((tmc.M1A.x + motor.R.x) / 2, tmc.M1A.y + 0.5)).label(
        "J3 screw term.", fontsize=9, color=NOTE)

    # ---------------- Encoder ----------------
    enc = elm.Ic(
        pins=[pin("VCC", "left"), pin("GND", "left", "G"), pin("CLK", "right"),
              pin("DT", "right"), pin("SW", "right")],
        size=(3.4, 3.0), label="EC11\nencoder\n(J4)", lblsize=10, pinspacing=0.7,
    ).theta(0).at((esp_x - 1.0, esp_y - 7.5))
    d += enc
    stub(d, enc.VCC, "left", "+3V3", V33, 1.0, "left")
    gnd(d, enc.G, "left", 1.0)
    stub(d, enc.CLK, "right", "ENC_CLK", SIG, 1.0)
    stub(d, enc.DT, "right", "ENC_DT", SIG, 1.0)
    stub(d, enc.SW, "right", "ENC_SW", SIG, 1.0)

    # ---------------- OLED ----------------
    oled = elm.Ic(
        pins=[pin("VCC", "left"), pin("GND", "left", "G"),
              pin("SDA", "right"), pin("SCL", "right")],
        size=(3.6, 2.6), label="SSD1306\nOLED\n0x3C\n(J5)", lblsize=9, pinspacing=0.9,
    ).theta(0).at((esp_x + 9.0, esp_y - 7.5))
    d += oled
    stub(d, oled.VCC, "left", "+3V3*", V33, 1.0, "left")
    gnd(d, oled.G, "left", 1.0)
    stub(d, oled.SDA, "right", "SDA", SIG, 1.0)
    stub(d, oled.SCL, "right", "SCL", SIG, 1.0)

    # ---------------- E-stop sense (contact #2) ----------------
    YEL = "#b7950b"
    sx, sy = esp_x + 18.0, esp_y - 7.0
    d += (rpu := elm.Resistor().at((sx, sy + 2.2)).down().length(2.2).color(V33).label("R2 10k", "left", fontsize=10))
    d += elm.Label().at(rpu.start).label("+3V3", loc="top", fontsize=10, color=V33)
    d += (sn := elm.Dot().at(rpu.end).color(YEL))
    d += (sl := elm.Line().at(sn.center).left().length(3.0).color(YEL))
    d += (cn := elm.Dot().at((sn.center[0] - 1.5, sn.center[1])).color(YEL))
    d += (cs := elm.Capacitor().at(cn.center).down().length(1.6).color(YEL).label("C2 100nF", "left", fontsize=10))
    d += elm.Ground().at(cs.end).color(GND)
    d += elm.Label().at(sl.end).label("ESTOP_SENSE", loc="left", fontsize=11, color=YEL)
    d += elm.Line().at(sn.center).right().length(1.2).color(YEL)
    d += elm.Dot(open=True).label("J6-1", "top", fontsize=9)
    d += (s1b := elm.Button(nc=True).down().length(2.2).color(YEL))
    d += elm.Label().at((s1b.center[0] + 0.9, s1b.center[1])).label("S1b E-STOP NC #2\n(2nd contact block,\nsame mushroom)", halign="left", fontsize=10, color=YEL)
    d += elm.Dot(open=True).label("J6-2", "right", fontsize=9)
    d += elm.Line().down().length(0.4).color(GND)
    d += elm.Ground().color(GND)

    # ---------------- Notes ----------------
    notes = (
        "NOTES\n"
        "1. One common GND: SMPS -V, buck IN-/OUT-, ESP32 GND, TMC2209 both GNDs, encoder, OLED, C1, C2.\n"
        "2. E-stop S1a (NC) breaks motor 24 V in hardware. S1b (2nd NC block) -> GPIO19: LOW = normal, HIGH = pressed\n"
        "    or wire broken (fail-safe). PROPOSAL: firmware latches STOPPED + EN high on HIGH; restart needs release + button.\n"
        "    If the E-stop has only ONE NC block: omit S1b/R2, feed GPIO34 from VM_SW via 100k (top) / 10k (bottom) divider\n"
        "    (23.8 V -> 2.2 V). 24 V present = normal, 0 V = stopped.\n"
        "3. *GPIO19 sense is a proposal, not in firmware yet. *OLED VCC: confirm module accepts 3.3 V (most do).\n"
        "4. MS1/MS2 to GND = 1/8 microstep (TMC2209 internal pull-downs give the same if left open). Firmware assumes 1/8.\n"
        "    CONFIRM with Roni. Jumpers let you change later: MS1 high = 1/32, MS2 high = 1/64, both high = 1/16.\n"
        "5. R1 holds EN high (driver off) while ESP32 is in reset/boot. VREF unchanged (0.51 V).\n"
        "6. UNKNOWN / VERIFY: E-stop contact ratings, TMC2209 clone VM rating, buck module rating, wire sizes.\n"
        "7. Never plug/unplug motor (J3) with power on. Power-off before inserting modules into sockets."
    )
    d += elm.Label().at((esp_x - 4.0, esp_y - 12.3)).label(notes, halign="left", valign="top",
                                                            fontsize=10, color="#222")
    d += elm.Label().at((esp_x - 4.0, 7.5)).label(
        "Motorized turntable - low-voltage perfboard schematic  (rev A, 2026-12-10)",
        halign="left", fontsize=15, color="#111")

    d.save(str(HERE / "schematic.svg"))
    d.save(str(HERE / "schematic.png"), dpi=130)
