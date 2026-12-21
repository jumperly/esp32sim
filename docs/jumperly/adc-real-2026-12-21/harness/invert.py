"""Inverse codes from the compiled ESP-IDF v5.5.5 forward tables (out/*.txt).
Rule: V rounded to whole mV; V < 0 -> 0; V above the top point (max of the curve) -> 4095; else the code
whose calibrated mV is nearest to V, ties -> the smaller code. S3 atten 3: the curve is the firmware's
own arithmetic without the uint64 wrap (exact.py), the firmware's wrapped value is reported beside it.
This transcribes the ESP-IDF v5.5.5 ADC calibration (the S3 curve fitting's arithmetic, coefficients and
reference points), copyright 2015-2023 Espressif Systems (Shanghai) CO LTD, Apache-2.0: see
esp-periph/LICENSE-ADC at the root of this repository."""
import sys, pathlib, json
sys.path.insert(0, str(pathlib.Path(__file__).parent))
out = pathlib.Path(sys.argv[1])
fw = {}
for f in ["esp32.txt", "esp32s3.txt", "esp32c3.txt", "esp32c6.txt"]:
    for line in (out / f).read_text().splitlines():
        p = line.split(); fw[(p[0], int(p[1]), int(p[2]), int(p[3]))] = [int(x) for x in p[4:]]
S3 = {1: ([(644403418269478,10**15,-1),(644334888647536,10**16,-1),(1297891447611,10**16,1),(70769718,10**15,-1),(13515,10**15,1)], 900),
      2: ([(12247719764336924,10**16,1),(755717904943462,10**16,-1),(1478791187119,10**16,1),(79672528,10**15,-1),(15038,10**15,1)], 915)}
def s3_exact(unit, raw):
    co, digi = S3[unit]; a = 65536 * 850 // digi; v = raw * a // 65536
    if v == 0: return 0
    var = 1; err = 0
    for i, (c, d, s) in enumerate(co):
        if i > 0: var *= v
        err += (var * c // d) * s
    return v - err
def curve(chip, unit, atten):
    t = list(fw[(chip, unit, atten, 12)])
    if chip == "s3" and atten == 3:
        exact = [s3_exact(unit, r) for r in range(4096)]
        diff = [r for r in range(4096) if exact[r] != t[r]]
        t = exact
        return t, diff
    return t, []
def envelope(t):
    m = -1; g = []
    for v in t:
        m = max(m, v); g.append(m)
    return g
def code(t, mv):
    t = envelope(t) if ENVELOPE else t
    if mv < 0: return 0
    top = max(t)
    if mv > top: return 4095
    best, bd = 0, None
    for r, v in enumerate(t):
        d = abs(v - mv)
        if bd is None or d < bd: best, bd = r, d
    return best
ENVELOPE = "--envelope" in sys.argv
volts = [0.1, 0.5, 1.0, 1.5, 1.65, 2.0, 2.5, 2.8, 3.0, 3.1, 3.3]
res = {}
for chip, unit in [("esp32",1),("esp32",2),("s3",1),("s3",2),("c3",1),("c6",1)]:
    for atten in range(4):
        t, diff = curve(chip, unit, atten)
        top = max(t)
        first4095 = top + 1
        row = []
        for v in volts:
            mv = round(v * 1000)
            c = code(t, mv)
            row.append((v, c, fw[(chip, unit, atten, 12)][c]))
        key = f"{chip} ADC{unit} atten{atten}"
        res[key] = {"top": top, "top_raw": t.index(top), "first4095_mV": first4095, "rows": row, "wrap_differs_from_raw": diff[:1]}
        if atten == 3 or "1.65" in sys.argv:
            print(key, "top", top, "@", t.index(top), "4095 from", first4095, "mV", "| wrap from raw", diff[:1])
            print("   ", "  ".join(f"{v}V:{c}/{m}" for v, c, m in row))
json.dump(res, open(out / "inverse.json", "w"), indent=1)
# monotonic check
for chip, unit in [("esp32",1),("esp32",2),("s3",1),("s3",2),("c3",1),("c6",1)]:
    for atten in range(4):
        t, _ = curve(chip, unit, atten)
        prev = -1; ok = True
        for mv in range(0, 3401):
            c = code(t, mv)
            if c < prev: ok = False; print("NONMONO", chip, unit, atten, mv, prev, c); break
            prev = c
