#!/usr/bin/env python3
"""Genera esp32/include/mapa_ref.h a partir de Lago.dxf.

El navegador (esp32/src/nav_logic.c) se ubica comparando cuanto giro el rumbo
en los ultimos metros con lo que giraria siguiendo la pared del lago a
MAPA_D_REF con el borde a la izquierda (la "firma" de la pared). Este script
calcula esa trayectoria de referencia a partir del mapa:

  - el borde del lago (capa 02) y la isla (capa 01, el contorno exterior);
  - la curva paralela al borde, hacia adentro, a D_REF (campo de distancia
    en una grilla y su curva de nivel);
  - el rumbo a lo largo de la curva, cada RES metros, y el giro en los
    ultimos W metros;
  - los tramos donde, mirando a la derecha, la isla esta cerca y de frente:
    ahi el navegador puede cruzar a la isla.

El DXF esta en metros aunque el encabezado diga milimetros.

    python3 scripts/gen_mapa.py            # escribe esp32/include/mapa_ref.h
    python3 scripts/gen_mapa.py --figura   # ademas, scripts/mapa_ref.png

Usa numpy y matplotlib (scripts/environment.yml).
"""
import argparse
import math
import os

import numpy as np

RAIZ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

D_REF = 0.7        # distancia a la pared que mantiene el navegador (m)
RES = 0.1          # paso de la grilla del filtro a lo largo del borde (m)
W = 2.0            # ventana del giro que compara el filtro (m)
GRILLA = 0.03      # celda del campo de distancia (m)

# Cruce a la isla: mirando a la derecha (perpendicular al rumbo), la isla a
# menos de CRUCE_DIST y casi de frente (coseno de incidencia > CRUCE_COS).
CRUCE_DIST = 1.6
CRUCE_COS = 0.85
CRUCE_HUECO = 0.6  # se cierran los huecos mas cortos que esto (m)
CRUCE_MARGEN = 2.0 # el centro de la zona: a esto de los dos extremos (m)


# ------------------------------------------------------------------ DXF

def leer_dxf(ruta):
    """Polilineas (LWPOLYLINE) del DXF: lista de (capa, cerrada, puntos, bulges)."""
    with open(ruta, encoding="latin-1") as f:
        lineas = f.read().splitlines()
    pares = [(lineas[i].strip(), lineas[i + 1].strip())
             for i in range(0, len(lineas) - 1, 2)]
    polis = []
    seccion = None
    actual = None
    for i, (cod, val) in enumerate(pares):
        if cod == "2" and i > 0 and pares[i - 1] == ("0", "SECTION"):
            seccion = val
            continue
        if seccion != "ENTITIES":
            continue
        if cod == "0":
            actual = {"t": val, "capa": None, "flags": 0, "p": [], "b": []} \
                if val == "LWPOLYLINE" else None
            if actual is not None:
                polis.append(actual)
            continue
        if actual is None:
            continue
        if cod == "8":
            actual["capa"] = val
        elif cod == "70":
            actual["flags"] = int(val)
        elif cod == "10":
            actual["p"].append([float(val), None])
            actual["b"].append(0.0)
        elif cod == "20":
            actual["p"][-1][1] = float(val)
        elif cod == "42":
            actual["b"][-1] = float(val)
    return [(p["capa"], bool(p["flags"] & 1), p["p"], p["b"]) for p in polis]


def arco(p0, p1, bulge, paso):
    """Puntos de un tramo con bulge (arco), sin el punto final."""
    if abs(bulge) < 1e-9:
        return [p0]
    (x0, y0), (x1, y1) = p0, p1
    th = 4 * math.atan(bulge)
    c = math.hypot(x1 - x0, y1 - y0)
    r = c / (2 * math.sin(th / 2))
    mx, my = (x0 + x1) / 2, (y0 + y1) / 2
    d = r * math.cos(th / 2)
    ux, uy = (x1 - x0) / c, (y1 - y0) / c
    cx, cy = mx - uy * d, my + ux * d
    a0 = math.atan2(y0 - cy, x0 - cx)
    n = max(2, int(abs(r * th) / paso))
    return [[cx + abs(r) * math.cos(a0 + th * t), cy + abs(r) * math.sin(a0 + th * t)]
            for t in np.linspace(0, 1, n, endpoint=False)]


def densificar(pts, paso):
    """Poligono cerrado con un punto cada <= paso."""
    out = []
    for a, b in zip(pts, pts[1:] + pts[:1]):
        n = max(1, int(math.dist(a, b) / paso))
        out += [[a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t]
                for t in np.arange(n) / n]
    return np.array(out)


def area(poly):
    x, y = poly[:, 0], poly[:, 1]
    return 0.5 * float(np.sum(x * np.roll(y, -1) - np.roll(x, -1) * y))


def cargar_mapa(ruta):
    polis = leer_dxf(ruta)
    bordes = [p for p in polis if p[0] == "02" and p[1]]
    islas = [p for p in polis if p[0] == "01" and p[1]]
    if len(bordes) != 1 or not islas:
        raise SystemExit("Lago.dxf: se esperaba un borde cerrado en la capa 02 "
                         "y la isla en la capa 01")
    _, _, pts, bul = bordes[0]
    borde = []
    for i in range(len(pts)):
        borde += arco(pts[i], pts[(i + 1) % len(pts)], bul[i], 0.05)
    borde = densificar(borde, 0.05)
    # La isla tiene dos contornos: el exterior es el de mayor area.
    isla = max((np.array(p[2]) for p in islas), key=lambda q: abs(area(q)))
    return borde, isla


# ----------------------------------------------------------- geometria

def dist_segmentos(P, A, B):
    """Distancia de cada punto de P al conjunto de segmentos A->B."""
    E = B - A
    EE = np.einsum("ij,ij->i", E, E)
    out = np.full(len(P), np.inf)
    for k in range(0, len(P), 4000):
        p = P[k:k + 4000, None, :]
        t = np.clip(np.einsum("pij,ij->pi", p - A, E) / EE, 0, 1)
        q = A + E * t[..., None]
        out[k:k + 4000] = np.min(np.hypot(*(p - q).transpose(2, 0, 1)), axis=1)
    return out


def curva_paralela(borde, d):
    """La curva a distancia d del borde, hacia adentro, en el sentido en que
    el borde queda a la izquierda."""
    from matplotlib.path import Path
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    x0, y0 = borde.min(axis=0) - 0.5
    x1, y1 = borde.max(axis=0) + 0.5
    xs = np.arange(x0, x1, GRILLA)
    ys = np.arange(y0, y1, GRILLA)
    X, Y = np.meshgrid(xs, ys)
    P = np.column_stack([X.ravel(), Y.ravel()])
    dist = dist_segmentos(P, borde, np.roll(borde, -1, axis=0))
    adentro = Path(borde).contains_points(P)
    campo = np.where(adentro, dist, -dist).reshape(X.shape)

    cs = plt.contour(X, Y, campo, levels=[d])
    caminos = cs.allsegs[0]
    plt.close("all")
    curva = max(caminos, key=len)
    if np.allclose(curva[0], curva[-1]):
        curva = curva[:-1]
    # Borde a la izquierda: dentro del lago, eso es sentido horario.
    if area(curva) > 0:
        curva = curva[::-1]
    return curva


def remuestrear(curva, paso, inicio):
    """Puntos cada paso a lo largo de la curva cerrada, desde el mas cercano
    a inicio. Devuelve (puntos, perimetro)."""
    i0 = int(np.argmin(np.hypot(*(curva - inicio).T)))
    c = np.roll(curva, -i0, axis=0)
    c = np.vstack([c, c[:1]])
    seg = np.hypot(*np.diff(c, axis=0).T)
    s = np.concatenate([[0], np.cumsum(seg)])
    P = s[-1]
    n = int(round(P / paso))
    paso_real = P / n
    g = np.arange(n) * paso_real
    return np.column_stack([np.interp(g, s, c[:, 0]),
                            np.interp(g, s, c[:, 1])]), P, paso_real


def rumbo(pts, paso, suavizado=0.3):
    """Rumbo (rad, antihorario) desenrollado, suavizado sobre una ventana."""
    n = len(pts)
    k = max(1, int(round(suavizado / paso / 2)))
    d = np.roll(pts, -k, axis=0) - np.roll(pts, k, axis=0)
    th = np.unwrap(np.arctan2(d[:, 1], d[:, 0]))
    return th


def rayo(o, ang, A, B):
    """Primer impacto de un rayo contra los segmentos A->B: (dist, |cos|)."""
    d = np.array([math.cos(ang), math.sin(ang)])
    E = B - A
    den = d[0] * E[:, 1] - d[1] * E[:, 0]
    AO = A - o
    with np.errstate(divide="ignore", invalid="ignore"):
        t = (AO[:, 0] * E[:, 1] - AO[:, 1] * E[:, 0]) / den
        u = (AO[:, 0] * d[1] - AO[:, 1] * d[0]) / den
    ok = (np.abs(den) > 1e-12) & (t > 1e-6) & (u >= 0) & (u <= 1)
    if not ok.any():
        return math.inf, 0.0
    i = np.where(ok)[0][np.argmin(t[ok])]
    L = math.hypot(*E[i])
    nrm = np.array([-E[i, 1], E[i, 0]]) / L
    return float(t[i]), abs(float(d @ nrm))


def zona_cruce(pts, th, isla, paso):
    A, B = isla, np.roll(isla, -1, axis=0)
    n = len(pts)
    dcr = np.full(n, np.inf)
    cruce = np.zeros(n, bool)
    for i in range(n):
        d, c = rayo(pts[i], th[i] - math.pi / 2, A, B)
        dcr[i] = d
        cruce[i] = d < CRUCE_DIST and c > CRUCE_COS
    hueco = int(round(CRUCE_HUECO / paso))
    for k in range(1, hueco + 1):
        cruce = cruce | (np.roll(cruce, k) & np.roll(cruce, -k))
    m = int(round(CRUCE_MARGEN / paso))
    centro = cruce.copy()
    for k in range(1, m + 1):
        centro &= np.roll(cruce, k) & np.roll(cruce, -k)
    return cruce, centro, dcr


# --------------------------------------------------------------- salida

def escribir_header(ruta, P, paso, giro, dpsi, centro, dcr):
    n = len(dpsi)

    def filas(vals, fmt, por_fila=8):
        out = []
        for k in range(0, len(vals), por_fila):
            out.append("    " + ", ".join(fmt(v) for v in vals[k:k + por_fila]) + ",")
        return "\n".join(out)

    d_cruce = np.where(centro, dcr, 0.0)
    texto = f"""// GENERADO por scripts/gen_mapa.py a partir de Lago.dxf: no editar a mano.
// Referencia del navegador (nav_logic.c): la trayectoria siguiendo la pared
// del lago a MAPA_D_REF, con el borde a la izquierda (sentido horario).
#pragma once

#include <stdint.h>

#define MAPA_N            {n}
#define MAPA_RES_M        {paso:.6f}f   // paso de la grilla a lo largo del borde
#define MAPA_PERIMETRO_M  {P:.4f}f
#define MAPA_GIRO_TOTAL   {giro:.6f}f   // rad en una vuelta (-2 pi: horario)
#define MAPA_D_REF_M      {D_REF:.3f}f      // distancia a la pared
#define MAPA_W_M          {W:.3f}f      // ventana del giro de la firma

// Giro del rumbo (rad, antihorario) en los ultimos MAPA_W_M al llegar a cada
// punto de la grilla.
static const float MAPA_DPSI[MAPA_N] = {{
{filas(dpsi, lambda v: f"{round(v, 5) + 0.0:+.5f}f")}
}};

// 1 = centro de una zona de cruce: girando 90 grados a la derecha, la isla
// queda de frente a MAPA_D_CRUCE metros.
static const uint8_t MAPA_CRUCE[MAPA_N] = {{
{filas(centro.astype(int), lambda v: str(v), 24)}
}};

static const float MAPA_D_CRUCE[MAPA_N] = {{
{filas(d_cruce, lambda v: f"{v:.3f}f")}
}};
"""
    with open(ruta, "w") as f:
        f.write(texto)


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--dxf", default=os.path.join(RAIZ, "Lago.dxf"))
    ap.add_argument("--salida", default=os.path.join(RAIZ, "esp32", "include", "mapa_ref.h"))
    ap.add_argument("--figura", action="store_true", help="guardar scripts/mapa_ref.png")
    a = ap.parse_args()

    borde, isla = cargar_mapa(a.dxf)
    curva = curva_paralela(borde, D_REF)
    # s = 0 sobre la pared recta de x = 4.55, como referencia facil de ubicar.
    pts, P, paso = remuestrear(curva, RES, np.array([4.55 - D_REF, -10.0]))
    th = rumbo(pts, paso)
    n = len(pts)
    giro = float(th[-1] - th[0] + (np.angle(np.exp(1j * (th[0] - th[-1])))))
    giro = -2 * math.pi if abs(giro + 2 * math.pi) < 0.5 else giro
    # Rumbo periodico: cada vuelta suma giro.
    k = int(round(W / paso))
    th_ext = np.concatenate([th[n - k:] - giro, th])
    dpsi = th_ext[k:] - th_ext[:n]
    cruce, centro, dcr = zona_cruce(pts, th, isla, paso)

    escribir_header(a.salida, P, paso, giro, dpsi, centro, dcr)
    print(f"perimetro {P:.2f} m, {n} puntos cada {paso * 100:.1f} cm, "
          f"giro {math.degrees(giro):.1f} grados")
    print(f"zona de cruce: {cruce.mean() * 100:.0f} % del recorrido, "
          f"centro {centro.mean() * 100:.0f} %")
    print(f"-> {os.path.relpath(a.salida, RAIZ)}")

    if a.figura:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(1, 2, figsize=(13, 6))
        ax[0].plot(*np.vstack([borde, borde[:1]]).T, "k", lw=1)
        ax[0].plot(*np.vstack([isla, isla[:1]]).T, "k", lw=1)
        ax[0].plot(*pts.T, "b", lw=0.8, label=f"referencia a {D_REF} m")
        ax[0].plot(*pts[centro].T, "g.", ms=3, label="centro de zona de cruce")
        ax[0].plot(*pts[0], "ro", label="s = 0")
        ax[0].set_aspect("equal"); ax[0].legend(fontsize=8); ax[0].set_title("Lago.dxf")
        s = np.arange(n) * paso
        ax[1].plot(s, np.degrees(dpsi))
        ax[1].set_xlabel("s (m)"); ax[1].set_ylabel(f"giro en {W} m (grados)")
        ax[1].set_title("firma de la pared"); ax[1].grid(alpha=0.3)
        out = os.path.join(RAIZ, "scripts", "mapa_ref.png")
        fig.tight_layout(); fig.savefig(out, dpi=110)
        print(f"-> {os.path.relpath(out, RAIZ)}")


if __name__ == "__main__":
    main()
