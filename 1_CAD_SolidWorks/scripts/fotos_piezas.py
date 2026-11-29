"""Iconos isometricos de cada pieza del Delta (para los bloques de Simulink).
1) SolidWorks exporta cada pieza a STL (no modifica las piezas).
2) Python la dibuja con sombreado, fondo blanco y sin ejes de referencia -> CAD/iso_<pieza>.png"""
import os
import types

import numpy as np
import pythoncom
import win32com.client as wc
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

CAD = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))  # carpeta cad/ del repo
STL = os.path.join(CAD, "stl"); os.makedirs(STL, exist_ok=True)
PIEZAS = {"Base": "#8c8c8c", "Brazo": "#4a7fb5", "Antebrazo": "#6aa0d0", "Plataforma": "#d4a017", "Cruceta": "#707070"}
cv = lambda x: x() if isinstance(x, types.MethodType) else x
NONE = wc.VARIANT(pythoncom.VT_DISPATCH, None)
I4 = lambda: wc.VARIANT(pythoncom.VT_BYREF | pythoncom.VT_I4, 0)

def exportar_stl():
    sw = wc.Dispatch("SldWorks.Application")
    for p in PIEZAS:
        ruta = os.path.join(CAD, p + ".SLDPRT")
        ya_abierta = sw.GetOpenDocumentByName(ruta) is not None
        m = sw.OpenDoc6(ruta, 1, 1, "", I4(), I4())
        m = sw.ActivateDoc3(p + ".SLDPRT", False, 0, I4())     # el STL sale de la pieza activa
        ok = m.Extension.SaveAs(os.path.join(STL, p + ".STL"), 0, 1, NONE, I4(), I4())
        if not ya_abierta:
            sw.CloseDoc(p + ".SLDPRT")
        print("STL", p, ok)

def leer_stl(f):
    d = open(f, "rb").read()
    if d[:5] == b"solid" and b"facet" in d[:300]:                    # ASCII
        v = [list(map(float, l.split()[1:])) for l in d.decode().splitlines() if l.strip().startswith("vertex")]
        return np.array(v).reshape(-1, 3, 3)
    n = np.frombuffer(d, dtype="<u4", count=1, offset=80)[0]
    rec = np.frombuffer(d, dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]), count=n, offset=84)
    return rec["v"].astype(float)

def dibujar(p, color):
    T = leer_stl(os.path.join(STL, p + ".STL"))
    P = T.reshape(-1, 3)
    ext = P.max(0) - P.min(0)
    # piezas planas (base, plataforma): su eje mas delgado queda vertical
    if p in ("Base", "Plataforma"):
        k = int(np.argmin(ext)); orden = [i for i in range(3) if i != k] + [k]
        T = T[:, :, orden]
    T = T - T.reshape(-1, 3).mean(0)
    nrm = np.cross(T[:, 1] - T[:, 0], T[:, 2] - T[:, 0])
    nrm /= np.linalg.norm(nrm, axis=1, keepdims=True) + 1e-12
    luz = np.array([0.4, -0.5, 0.8]); luz /= np.linalg.norm(luz)
    s = 0.45 + 0.55 * np.clip(np.abs(nrm @ luz), 0, 1)
    base = np.array(matplotlib.colors.to_rgb(color))
    fig = plt.figure(figsize=(8, 8), dpi=100)
    ax = fig.add_axes([0, 0, 1, 1], projection="3d")
    ax.add_collection3d(Poly3DCollection(T, facecolors=np.clip(base * s[:, None], 0, 1), edgecolors="none"))
    r = np.abs(T).max()
    ax.set_xlim(-r, r); ax.set_ylim(-r, r); ax.set_zlim(-r, r)
    ax.set_box_aspect((1, 1, 1)); ax.view_init(elev=28, azim=-55); ax.set_axis_off()
    out = os.path.join(CAD, "iso_" + p.lower() + ".png")
    fig.savefig(out, facecolor="white"); plt.close(fig)
    from PIL import Image, ImageOps                       # recortar blanco y dejar cuadrado
    im = Image.open(out).convert("RGB")
    caja = ImageOps.invert(im).getbbox()
    im = im.crop(caja)
    lado = int(max(im.size) * 1.10)
    cuadro = Image.new("RGB", (lado, lado), (255, 255, 255))
    cuadro.paste(im, ((lado - im.size[0]) // 2, (lado - im.size[1]) // 2))
    cuadro.resize((300, 300), Image.LANCZOS).save(out)
    print("icono", out)

if __name__ == "__main__":
    exportar_stl()
    for p, c in PIEZAS.items():
        dibujar(p, c)
