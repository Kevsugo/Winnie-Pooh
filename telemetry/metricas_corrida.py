#!/usr/bin/env python3
"""
metricas_corrida.py  -  métricas de una corrida del seguidor de línea (sin dependencias de la interfaz).

Uso desde la consola (analiza uno o varios CSV de la carpeta corridas/):
    python metricas_corrida.py corridas/corrida_20261209_210122.csv [otro.csv ...]

Uso desde otro programa:
    from metricas_corrida import metricas, texto
    m = metricas(cols, ts, params)      # cols: dict nombre -> np.ndarray; ts: periodo [s]
    print(texto(m))

Columnas que usa (las que falten se omiten, las métricas dependientes se saltan):
    lpos giro vbase ref_1 ref_2 rpmf_1 rpmf_2 u_1 u_2 fase lest
    opcionales (firmware nuevo): vbo sat_u1 sat_u2 sat_giro vb_rec L0..L15
"""
import csv
import json
import sys

import numpy as np

PWM_MAX = 4095.0
RPM_A_MS = 3.14159265 * 0.023 / 60.0          # 1 RPM de rueda de 23 mm = 1.2043 mm/s
POS_MAX = 45.0
NUM_SENS = 16
PASO = 2 * POS_MAX / (NUM_SENS - 1)             # 6 mm
XS = np.linspace(-POS_MAX, POS_MAX, NUM_SENS)
UMBRAL_LINEA = 0.5 * 1023.0                      # sensor "sobre la línea"
META_MS = 1.5                                    # velocidad objetivo de la competencia [m/s]


def _pct(x):
    return 100.0 * float(np.mean(x)) if len(x) else float("nan")


def _episodios(mask):
    """Tramos consecutivos True: devuelve (inicios, fines) como índices [ini, fin)."""
    m = np.asarray(mask, dtype=int)
    d = np.diff(np.r_[0, m, 0])
    return np.where(d == 1)[0], np.where(d == -1)[0]


def _t63(ref, y, ts):
    """Tiempo mediano [ms] que tarda la rueda en llegar al 63 % de un escalón de consigna."""
    out = []
    i = 3
    n = len(ref)
    while i < n - 25:
        if abs(ref[i + 1] - ref[i - 1]) > 250 and abs(ref[i + 3] - ref[i + 1]) < 60:
            y0, tgt = y[i - 1], ref[i + 3]
            if abs(tgt - y0) > 250:
                for k in range(1, 24):
                    if (y[i + k] - y0) / (tgt - y0) >= 0.63:
                        out.append(k * ts)
                        break
            i += 12
        i += 1
    return (1000.0 * float(np.median(out)), len(out)) if out else (float("nan"), 0)


def centroide(L, piso_rel=0.10):
    """Centroide ponderado de L (n,16) con piso relativo al máximo de cada muestra. NaN si no hay línea."""
    L = np.asarray(L, dtype=float)
    mx = L.max(axis=1, keepdims=True)
    w = np.clip(L - piso_rel * mx, 0.0, None)
    s = w.sum(axis=1)
    pos = (w * XS).sum(axis=1) / np.where(s > 0, s, np.nan)
    pos[mx[:, 0] < 0.4 * 1023.0] = np.nan
    return pos


def metricas(c, ts, params=None):
    """c: dict nombre->array. Devuelve dict con 'secciones' (lista de (titulo, [(etiqueta, valor, nota)])) y 'datos'."""
    g = lambda k: np.asarray(c[k], dtype=float) if k in c else None
    n = len(c["lpos"])
    T = n * ts
    lpos, giro, vbase = g("lpos"), g("giro"), g("vbase")
    fase = g("fase")
    lest = g("lest")
    if lest is None:
        lest = np.where(fase == 0, 1.0, 2.0)
    en_linea = lest == 1
    d = {}
    sec = []

    # ---------- generales
    gen = [("Duración", f"{T:.1f} s", f"{n} muestras de {ts * 1000:.0f} ms")]
    d["duracion_s"] = T

    # ---------- pérdidas de línea
    ini, fin = _episodios(~en_linea)
    dur = (fin - ini) * ts
    perd = [
        ("Pérdidas de línea", f"{len(ini)}", f"{60.0 * len(ini) / T:.1f} por minuto" if T > 0 else ""),
        ("Tiempo sin línea", f"{_pct(~en_linea):.1f} %", f"{float(np.sum(dur)):.1f} s en total"),
    ]
    if len(dur):
        perd += [("Duración típica / máxima", f"{np.median(dur) * 1000:.0f} ms / {np.max(dur) * 1000:.0f} ms",
                  "mediana y episodio más largo (la regla da 15 s para recuperar)")]
        perd += [("Pérdidas > 0,5 s", f"{int(np.sum(dur > 0.5))}", "")]
    if fase is not None:
        perd += [("Fase: siguiendo / inercia / búsqueda",
                  f"{_pct(fase == 0):.1f} % / {_pct(fase == 1):.1f} % / {_pct(fase == 2):.1f} %", "")]
    d.update(perdidas=int(len(ini)), pct_sin_linea=_pct(~en_linea), perdidas_por_min=60.0 * len(ini) / T if T else 0.0,
             perdida_max_s=float(np.max(dur)) if len(dur) else 0.0)

    # ---------- precisión de seguimiento
    pe = lpos[en_linea]
    seg = []
    if len(pe):
        seg = [
            ("|error| medio / RMS", f"{np.mean(np.abs(pe)):.1f} mm / {np.sqrt(np.mean(pe ** 2)):.1f} mm", "sobre ±45 mm"),
            ("|error| percentil 95", f"{np.percentile(np.abs(pe), 95):.1f} mm", ""),
            ("Dentro de ±6 mm / ±12 mm", f"{_pct(np.abs(pe) <= 6):.0f} % / {_pct(np.abs(pe) <= 12):.0f} %", "del tiempo con línea"),
            ("Cerca de los bordes (|pos| > 30 mm)", f"{_pct(np.abs(pe) > 30):.0f} %", ""),
        ]
        x = lpos - np.nanmean(lpos)
        f = np.fft.rfftfreq(n, ts)
        P = np.abs(np.fft.rfft(x))
        if n > 40:
            seg.append(("Oscilación dominante", f"{f[1 + int(np.argmax(P[1:]))]:.2f} Hz", "frecuencia del pico de la posición"))
        d.update(pos_abs_media=float(np.mean(np.abs(pe))), pos_rms=float(np.sqrt(np.mean(pe ** 2))))
        idx = np.where(en_linea)[0]
        cont = idx[1:][np.diff(idx) == 1]
        if len(cont):
            cong = np.abs(lpos[cont] - lpos[cont - 1]) < 1e-3
            seg.append(("Posición congelada (sin cambio entre muestras)", f"{_pct(cong):.0f} %", "meseta de los sensores saturados"))
            d["pos_congelada_pct"] = _pct(cong)

    # ---------- velocidad
    vel = []
    r1, r2 = g("rpmf_1"), g("rpmf_2")
    if r1 is not None and r2 is not None:
        v = (r1 + r2) / 2.0 * RPM_A_MS
        sig = en_linea & (fase == 0) if fase is not None else en_linea
        vo = g("vbo")
        obj_rpm = float(np.max(vo)) if vo is not None and np.max(vo) > 0 else float(np.max(vbase))
        obj = obj_rpm * RPM_A_MS
        vel = [
            ("Velocidad objetivo (consigna)", f"{obj:.2f} m/s", f"{obj_rpm:.0f} RPM de rueda; meta de la competencia {META_MS} m/s"),
            ("Velocidad máxima alcanzada", f"{float(np.max(v)):.2f} m/s", f"percentil 95: {np.percentile(v, 95):.2f} m/s"),
            ("Velocidad media de la corrida", f"{float(np.mean(v)):.2f} m/s", "incluye las pérdidas y la rampa inicial"),
            ("Velocidad media siguiendo la línea", f"{float(np.mean(v[sig])) if sig.any() else float('nan'):.2f} m/s", ""),
            ("Distancia recorrida (neta)", f"{float(np.sum(v) * ts):.1f} m", ""),
            ("Tiempo a ≥ 90 % del objetivo", f"{_pct(v >= 0.9 * obj):.0f} %", "del tiempo total"),
            ("Porcentaje de la meta de 1,5 m/s", f"{100.0 * float(np.mean(v[sig])) / META_MS if sig.any() else float('nan'):.0f} %",
             "velocidad media siguiendo / 1,5"),
        ]
        d.update(v_max_ms=float(np.max(v)), v_media_ms=float(np.mean(v)), v_obj_ms=obj,
                 v_media_siguiendo_ms=float(np.mean(v[sig])) if sig.any() else None)

    # ---------- saturaciones
    sat = []
    for m in (1, 2):
        u = g(f"u_{m}")
        s = g(f"sat_u{m}")
        if s is None and u is not None:
            s = (np.abs(u) >= 0.98 * PWM_MAX).astype(float)
        if s is not None:
            sat.append((f"Motor {m}: PWM saturado", f"{_pct(s > 0):.1f} %", f"|u| medio {np.mean(np.abs(u)) / PWM_MAX * 100:.0f} % del PWM" if u is not None else ""))
            d[f"sat_u{m}_pct"] = _pct(s > 0)
    sg = g("sat_giro")
    vlim = (params or {}).get("vlim")
    if sg is None and giro is not None and vlim:
        sg = (np.abs(giro) >= 0.98 * vlim).astype(float)
    if sg is not None:
        sat.append(("Giro del PID de posición saturado", f"{_pct(sg > 0):.1f} %", "límite por rueda (GM)"))
        d["sat_giro_pct"] = _pct(sg > 0)
    sv = g("vb_rec")
    if sv is not None:
        sat.append(("Velocidad base recortada por desaturación", f"{_pct(sv > 0):.1f} %", "no hay margen para v_base + giro"))
        d["vb_recortada_pct"] = _pct(sv > 0)

    # ---------- lazo de velocidad de las ruedas
    rue = []
    for m in (1, 2):
        ref, y = g(f"ref_{m}"), g(f"rpmf_{m}")
        if ref is not None and y is not None:
            t63, k = _t63(ref, y, ts)
            rue.append((f"Rueda {m}: error medio de velocidad", f"{np.mean(np.abs(ref - y)):.0f} RPM",
                        f"tiempo al 63 % de un escalón: {t63:.0f} ms ({k} escalones)" if k else "sin escalones claros"))
            d[f"t63_{m}_ms"] = t63

    # ---------- comparación de estimadores de posición (necesita L0..L15)
    est = []
    if all(f"L{i}" in c for i in range(NUM_SENS)):
        L = np.column_stack([np.asarray(c[f"L{i}"], dtype=float) for i in range(NUM_SENS)])
        cen = centroide(L)
        ok = en_linea & np.isfinite(cen)
        if ok.sum() > 10:
            alin = ok & (np.abs(lpos) < 8)
            if alin.sum() > 5:
                est.append(("Sensores sobre la línea con ella centrada", f"{np.median((L[alin] >= UMBRAL_LINEA).sum(axis=1)):.0f}",
                            "mediana de sensores con L ≥ 50 % (ancho de línea / 6 mm)"))
            idx = np.where(ok)[0]
            cont = idx[1:][np.diff(idx) == 1]
            if len(cont):
                jf = np.std(np.diff(lpos[ok]))
                jc = np.std(np.diff(cen[ok]))
                cf = _pct(np.abs(lpos[cont] - lpos[cont - 1]) < 1e-3)
                cc = _pct(np.abs(cen[cont] - cen[cont - 1]) < 1e-3)
                est.append(("Salto típico entre muestras (interpolador / centroide)", f"{jf:.2f} mm / {jc:.2f} mm", "menor = lectura más suave"))
                est.append(("Lectura congelada (interpolador / centroide)", f"{cf:.0f} % / {cc:.0f} %", ""))
                est.append(("Diferencia RMS entre ambos", f"{np.sqrt(np.mean((lpos[ok] - cen[ok]) ** 2)):.2f} mm", ""))
                d.update(salto_interp=float(jf), salto_centroide=float(jc))

    # ---------- neurona
    neu = []
    if all(k in c for k in ("nw0", "nw1", "nw2")):
        w = [float(np.asarray(c[k])[-1]) for k in ("nw0", "nw1", "nw2")]
        if any(abs(x) > 1e-6 for x in w):
            neu.append(("Pesos finales de la neurona (e, de, sesgo)", f"{w[0]:+.2f} / {w[1]:+.2f} / {w[2]:+.2f}", ""))
        else:
            neu.append(("Neurona", "sin aprendizaje (pesos en 0)", "GU<mu> la activa"))

    sec.append(("General", gen))
    sec.append(("Pérdidas de línea", perd))
    if seg:
        sec.append(("Seguimiento", seg))
    if vel:
        sec.append(("Velocidad", vel))
    if sat:
        sec.append(("Saturación de los controladores", sat))
    if rue:
        sec.append(("Lazo de velocidad de las ruedas", rue))
    if est:
        sec.append(("Posición: interpolador vs centroide", est))
    if neu:
        sec.append(("Neurona", neu))
    return {"secciones": sec, "datos": d}


def texto(m):
    out = []
    for titulo, filas in m["secciones"]:
        out.append(f"== {titulo}")
        for a, b, nota in filas:
            out.append(f"  {a:<52s} {b:<28s} {nota}")
    return "\n".join(out)


def leer_csv(ruta):
    with open(ruta, newline="") as f:
        r = csv.reader(f)
        cab = next(r)
        filas = np.array([[float(x) for x in fila] for fila in r if fila], dtype=float)
    cols = {nom: filas[:, i] for i, nom in enumerate(cab)}
    ts = float(np.median(np.diff(cols["t_s"]))) if "t_s" in cols and len(filas) > 1 else 0.025
    return cols, ts


def leer_params(ruta_csv):
    ruta = ruta_csv[:-4] + "_params.json" if ruta_csv.endswith(".csv") else ruta_csv + "_params.json"
    try:
        with open(ruta, encoding="utf-8") as f:
            return json.load(f)
    except (OSError, ValueError):
        return None


if __name__ == "__main__":
    for ruta in sys.argv[1:]:
        cols, ts = leer_csv(ruta)
        p = leer_params(ruta)
        print(f"\n######## {ruta}")
        print(texto(metricas(cols, ts, (p or {}).get("seg"))))
