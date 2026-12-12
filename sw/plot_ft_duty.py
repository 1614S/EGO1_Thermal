#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""plot_ft_duty.py —— 把 f–T 五档（duty 等功率替代法）画成 SVG。

数据：results/ft_duty_gear0..4.csv（每档 300 s，取末 60 s 均值）
输出：docs/figs/E13_ft_duty.svg
无第三方依赖（不需要 matplotlib）。
用法：python sw/plot_ft_duty.py
"""
import csv
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
GEARS = [0, 1, 2, 3, 4]
H = {0: 166, 1: 333, 2: 500, 3: 667, 4: 1000}
V, R = 5.0, 10.0          # 加热电源电压 / 陶瓷电阻
TAIL = 600                # 末 60 s = 600 帧（10 Hz）


def load(gear):
    path = os.path.join(ROOT, "results", "ft_duty_gear%d.csv" % gear)
    with open(path, "r", encoding="utf-8-sig") as f:
        rows = list(csv.DictReader(f))
    tail = rows[-TAIL:]
    tj = [float(r["tj_c"]) for r in tail]
    ta = [float(r["text_c"]) for r in tail]
    n = len(tj)
    return {
        "gear": gear,
        "f": float(rows[-1]["f_mhz"]),
        "duty": int(rows[-1]["duty_heat"]),
        "P": int(rows[-1]["duty_heat"]) / 1000.0 * V * V / R,
        "tj": sum(tj) / n,
        "sd": (sum((x - sum(tj) / n) ** 2 for x in tj) / n) ** 0.5,
        "amb": sum(ta) / n,
        "frames": len(rows),
    }


def linfit(xs, ys):
    n = len(xs)
    sx, sy = sum(xs), sum(ys)
    sxx = sum(x * x for x in xs)
    sxy = sum(x * y for x, y in zip(xs, ys))
    b = (n * sxy - sx * sy) / (n * sxx - sx * sx)
    a = (sy - b * sx) / n
    ybar = sy / n
    ss_res = sum((y - (a + b * x)) ** 2 for x, y in zip(xs, ys))
    ss_tot = sum((y - ybar) ** 2 for y in ys)
    return a, b, 1 - ss_res / ss_tot


def main():
    d = [load(g) for g in GEARS]
    a, b, r2 = linfit([x["P"] for x in d], [x["tj"] for x in d])

    W, Hh = 600, 380
    L, Rt, T, B = 78, 556, 46, 306
    fmax, tmin, tmax = 160.0, 40.0, 56.0

    def px(f):
        return L + (f / fmax) * (Rt - L)

    def py(t):
        return B - (t - tmin) / (tmax - tmin) * (B - T)

    o = []
    o.append("<svg xmlns='http://www.w3.org/2000/svg' width='%d' height='%d' "
             "font-family='Segoe UI,Arial' font-size='12'>" % (W, Hh))
    o.append("<rect width='%d' height='%d' fill='white'/>" % (W, Hh))
    o.append("<text x='%d' y='24' text-anchor='middle' font-size='13' font-weight='bold'>"
             "f–T 实测（占空比等功率替代：P ∝ f，5 V / 10 Ω 陶瓷电阻贴封装）</text>" % (W // 2))

    # 网格：温度 40…56 每 2 K
    t = tmin
    while t <= tmax + 1e-9:
        y = py(t)
        o.append("<line x1='%d' y1='%.1f' x2='%d' y2='%.1f' stroke='#eee'/>" % (L, y, Rt, y))
        o.append("<text x='%d' y='%.1f' text-anchor='end' fill='#555'>%.0f</text>" % (L - 8, y + 4, t))
        t += 2
    # 网格：频率 0…160 每 40 MHz
    f = 0
    while f <= fmax + 1e-9:
        x = px(f)
        o.append("<line x1='%.1f' y1='%d' x2='%.1f' y2='%d' stroke='#eee'/>" % (x, B, x, T))
        o.append("<text x='%.1f' y='%d' text-anchor='middle' fill='#555'>%.0f</text>" % (x, B + 20, f))
        f += 40
    o.append("<line x1='%d' y1='%d' x2='%d' y2='%d' stroke='#333'/>" % (L, B, Rt, B))
    o.append("<line x1='%d' y1='%d' x2='%d' y2='%d' stroke='#333'/>" % (L, B, L, T))

    # 点 + 折线
    pts = " ".join("%.1f,%.1f" % (px(x["f"]), py(x["tj"])) for x in d)
    o.append("<polyline points='%s' fill='none' stroke='#c0392b' stroke-width='2'/>" % pts)
    for x in d:
        cx, cy = px(x["f"]), py(x["tj"])
        o.append("<circle cx='%.1f' cy='%.1f' r='4' fill='#c0392b'/>" % (cx, cy))
        o.append("<text x='%.1f' y='%.1f' text-anchor='middle' fill='#c0392b' "
                 "font-size='11'>%.2f</text>" % (cx, cy - 10, x["tj"]))

    df = d[-1]["f"] - d[0]["f"]
    dT = d[-1]["tj"] - d[0]["tj"]
    o.append("<text x='%d' y='%d' fill='#666'>25→150 MHz："
             "ΔT = +%.1f K，dT/df = %.3f K/MHz</text>" % (L + 12, T + 18, dT, dT / df))
    o.append("<text x='%d' y='%d' fill='#666'>"
             "拟合 Tj = %.2f + %.2f·P，R² = %.3f</text>" % (L + 12, T + 38, a, b, r2))

    o.append("<text x='%d' y='%d' text-anchor='middle'>频率 f (MHz)</text>" % (W // 2, B + 64))
    o.append("<text x='16' y='%d' text-anchor='middle' transform='rotate(-90 16,%d)'>"
             "稳态结温 Tj (℃)</text>" % ((B + T) // 2, (B + T) // 2))
    o.append("</svg>")

    out = os.path.join(ROOT, "docs", "figs", "E13_ft_duty.svg")
    with open(out, "w", encoding="utf-8") as f:
        f.write("\n".join(o) + "\n")

    print("wrote", out)
    for x in d:
        print("gear%d f=%6.1f MHz H=%4d P=%.3f W  Tj=%.3f±%.3f  amb=%.2f  ΔT=%.2f  frames=%d"
              % (x["gear"], x["f"], x["duty"], x["P"], x["tj"], x["sd"], x["amb"],
                 x["tj"] - x["amb"], x["frames"]))
    print("fit: Tj = %.3f + %.3f*P   R2 = %.5f   dT/df = %.4f K/MHz" % (a, b, r2, dT / df))


if __name__ == "__main__":
    sys.exit(main())
