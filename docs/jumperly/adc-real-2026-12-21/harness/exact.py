# ESP-IDF v5.5.5 adc_cali_curve_fitting.c:142-145, 181-216 evaluated without the uint64 wrap (Python ints),
# S3 coefficients from esp32s3/curve_fitting_coefficients.c:26-52, digi/voltage from efuse/esp32s3/esp_efuse_rtc_calib.c:86-96.
# This transcribes the ESP-IDF v5.5.5 ADC calibration (arithmetic, coefficients and reference points), copyright
# 2015-2023 Espressif Systems (Shanghai) CO LTD, Apache-2.0: see esp-periph/LICENSE-ADC at the root of this repository.
S3 = {1: ([(644403418269478,10**15,-1),(644334888647536,10**16,-1),(1297891447611,10**16,1),(70769718,10**15,-1),(13515,10**15,1)], 900),
      2: ([(12247719764336924,10**16,1),(755717904943462,10**16,-1),(1478791187119,10**16,1),(79672528,10**15,-1),(15038,10**15,1)], 915)}
def i32(x):
    x &= 0xffffffff
    return x - (1 << 32) if x >= 1 << 31 else x
for unit, (co, digi) in S3.items():
    a = 65536 * 850 // digi
    def mv(raw, wrap):
        v = raw * a // 65536
        if v == 0: return 0
        var = 1; err = 0
        for i, (c, d, s) in enumerate(co):
            if i > 0: var = var * v
            t = var * c
            if wrap: t &= (1 << 64) - 1;
            t //= d
            err += (i32(t) if wrap else t) * s
            if wrap: err = i32(err)
        return v - err
    print("unit", unit, "coeff_a", a, "exact(3991)", mv(3991, False), "exact(4095)", mv(4095, False), "wrap(4095)", mv(4095, True), "exact(3802)", mv(3802, False))
    prev = -1; bad = 0
    for r in range(4096):
        m = mv(r, False)
        if m < prev - 2: bad += 1
        prev = m
    print(" exact drops >2:", bad)
