"""
Generador del CAD del robot Delta (3-RUU) en SolidWorks 2025 via API COM.

Arquitectura (Opcion 1): por cada pata
  BASE --(R, actuada)--> BRAZO --(U: cruceta codo)--> ANTEBRAZO --(U: cruceta muneca)--> PLATAFORMA
Cada junta universal U = pieza CRUCETA + 2 revolutas:
  eje 1 de la cruceta  || eje del motor (t_i)
  eje 2 de la cruceta  ⟂ eje 1 y ⟂ antebrazo (n_i)
=> la plataforma solo se traslada (igual que un Delta con paralelogramo).

Convenciones (marco mundo = marco de la BASE):
  Z hacia arriba, gravedad -Z. Origen en el centro de la base, en el plano de los ejes de motor.
  Pata i a gamma_i = 0, 120, 240 grados medidos desde +X.
  e_r = (cos g, sin g, 0) radial, t = (-sin g, cos g, 0) eje del motor.
  theta_i > 0 : brazo hacia ABAJO respecto a la horizontal.
Unidades: SI (m). La API de SolidWorks siempre trabaja en metros.
"""
import json
import math
import os
import types

import numpy as np
import pythoncom
import win32com.client as wc

# ----------------------------------------------------------------- parametros
OUT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))  # carpeta cad/ del repo
R = 0.15      # centro base -> eje de motor            [m]
L1 = 0.25     # brazo (proximal): eje motor -> centro cruceta codo
L2 = 0.55     # antebrazo (distal): centro cruceta codo -> centro cruceta muneca
RP = 0.05     # centro plataforma -> centro cruceta muneca
ZH = -0.55    # altura de la plataforma en la pose home (z del TCP)
GAM = [0.0, 120.0, 240.0]
MAT_AL = "6061-T6 (SS)"
MAT_AC = "AISI 1020"
MAT_DB = "solidworks materials"

cv = lambda x: x() if isinstance(x, types.MethodType) else x   # metodo sin args vs propiedad
NONE = wc.VARIANT(pythoncom.VT_DISPATCH, None)


def byref_int():
    return wc.VARIANT(pythoncom.VT_BYREF | pythoncom.VT_I4, 0)


def leg_frame(g_deg):
    g = math.radians(g_deg)
    er = np.array([math.cos(g), math.sin(g), 0.0])
    t = np.array([-math.sin(g), math.cos(g), 0.0])
    return er, t


# ----------------------------------------------------------------- SolidWorks
sw = wc.Dispatch("SldWorks.Application")
sw.Visible = True
sw.CloseAllDocuments(True)
TPL_P = sw.GetUserPreferenceStringValue(8)
TPL_A = sw.GetUserPreferenceStringValue(9)
os.makedirs(OUT, exist_ok=True)


class Part:
    def __init__(self, name):
        self.name = name
        self.m = sw.NewDocument(TPL_P, 0, 0, 0)
        self.sm = self.m.SketchManager
        self.fm = self.m.FeatureManager
        self.sm.AddToDB = True
        f = cv(self.m.FirstFeature)
        planes = []
        while f is not None:
            if cv(f.GetTypeName2) == "RefPlane":
                planes.append(f)
            f = cv(f.GetNextFeature)
        self.pl = {}
        for p, n in zip(planes[:3], ["PL_XY", "PL_XZ", "PL_YZ"]):
            p.Name = n
            self.pl[n] = p

    # --- croquis 2D sobre un plano por defecto
    def sketch(self, plane, draw):
        m, sm = self.m, self.sm
        m.ClearSelection2(True)
        self.pl[plane].Select2(False, 0)
        sm.InsertSketch(True)
        draw(sm)
        sm.InsertSketch(True)
        return m.FeatureByPositionReverse(0)

    def _extrude(self, sk, sd, d1, d2=0.0, mid=False, t0=0, off=0.0, fso=False):
        self.m.ClearSelection2(True)
        sk.Select2(False, 0)
        feat = self.fm.FeatureExtrusion2(sd, False, False, 6 if mid else 0, 0, d1, d2,
                                         False, False, False, False, 0.0, 0.0,
                                         False, False, False, False, True, True, True,
                                         t0, off, fso)
        if feat is None:
            raise RuntimeError(f"{self.name}: fallo extrusion")
        return feat

    def ext_z(self, draw, z0, z1):
        """Croquis en PL_XY (coordenadas = x,y del modelo) extruido entre z0 y z1."""
        sk = self.sketch("PL_XY", draw)
        if abs(z0 + z1) < 1e-12:
            return self._extrude(sk, True, z1 - z0, mid=True)
        if z0 >= 0:
            return self._extrude(sk, True, z1 - z0, t0=3 if z0 > 0 else 0, off=z0)
        if z1 <= 0:
            return self._extrude(sk, True, z1 - z0, t0=3, off=-z0, fso=True)
        return self._extrude(sk, False, z1, -z0)

    def ext_mid(self, plane, draw, depth):
        return self._extrude(self.sketch(plane, draw), True, depth, mid=True)

    # --- geometria de referencia (croquis 3D => coordenadas del modelo)
    def axis(self, name, p0, p1):
        m, sm = self.m, self.sm
        m.ClearSelection2(True)
        sm.Insert3DSketch(True)
        seg = sm.CreateLine(*map(float, p0), *map(float, p1))
        sm.Insert3DSketch(True)
        sk = m.FeatureByPositionReverse(0)
        sk.Name = "SK_" + name
        m.ClearSelection2(True)
        seg.Select4(False, NONE)
        if not m.InsertAxis2(True):
            raise RuntimeError(f"{self.name}: fallo eje {name}")
        ax = m.FeatureByPositionReverse(0)
        ax.Name = name
        self._hide(sk)

    def plane3(self, name, pts):
        m, sm = self.m, self.sm
        m.ClearSelection2(True)
        sm.Insert3DSketch(True)
        sp = [sm.CreatePoint(*map(float, p)) for p in pts]
        sm.Insert3DSketch(True)
        sk = m.FeatureByPositionReverse(0)
        sk.Name = "SK_" + name
        m.ClearSelection2(True)
        selmgr = m.SelectionManager
        for i, p in enumerate(sp):
            sd = cv(selmgr.CreateSelectData)
            sd.Mark = i
            p.Select4(True, sd)
        pl = self.fm.InsertRefPlane(4, 0, 4, 0, 4, 0)
        if pl is None:
            raise RuntimeError(f"{self.name}: fallo plano {name}")
        pl.Name = name
        self._hide(sk)

    def _hide(self, feat):
        try:
            self.m.ClearSelection2(True)
            feat.Select2(False, 0)
            cv(self.m.BlankSketch)
        except Exception:
            pass
        self.m.ClearSelection2(True)

    def finish(self, material):
        m = self.m
        m.SetMaterialPropertyName2("", MAT_DB, material)
        m.ForceRebuild3(False)
        path = os.path.join(OUT, self.name + ".SLDPRT")
        err, warn = byref_int(), byref_int()
        ok = m.Extension.SaveAs(path, 0, 1, NONE, err, warn)
        if not ok:
            raise RuntimeError(f"{self.name}: no se pudo guardar ({err.value})")
        mp = cv(m.Extension.CreateMassProperty)
        box = [round(v, 4) for v in m.GetPartBox(True)]
        info = dict(archivo=path, material=material, densidad=mp.Density, masa=mp.Mass,
                    cm=list(mp.CenterOfMass), caja=box)
        try:
            st = byref_int()
            arr = m.Extension.GetMassProperties2(1, st, False)
            info["inercia_cm_[Ixx,Iyy,Izz,Ixy,Izx,Iyz]"] = list(arr[6:12])
        except Exception as e:  # noqa
            info["inercia_cm"] = f"no disponible: {e}"
        print(f"  {self.name:<11} masa={mp.Mass:.4f} kg  rho={mp.Density:.0f}  caja={box}")
        return path, info


def poly(pts):
    def draw(sm):
        n = len(pts)
        for k in range(n):
            a, b = pts[k], pts[(k + 1) % n]
            sm.CreateLine(float(a[0]), float(a[1]), 0.0, float(b[0]), float(b[1]), 0.0)
    return draw


def rect_xy(x0, x1, y0, y1):
    return poly([(x0, y0), (x1, y0), (x1, y1), (x0, y1)])


def rect_leg(g, r0, r1, s0, s1):
    """Rectangulo en XY en coordenadas (radial, tangencial) de la pata a gamma=g."""
    er, t = leg_frame(g)
    return [tuple(r * er[:2] + s * t[:2]) for r, s in [(r0, s0), (r1, s0), (r1, s1), (r0, s1)]]


def circle(xc, yc, r):
    return lambda sm: sm.CreateCircleByRadius(float(xc), float(yc), 0.0, float(r))


info = {}
print("Creando piezas...")

# ----------------------------------------------------------------- BASE
p = Part("Base")
p.ext_z(circle(0, 0, 0.22), 0.030, 0.042)                     # placa superior
rects = []
for g in GAM:
    rects.append(rect_leg(g, R - 0.03, R + 0.03, 0.018, 0.075))   # carcasa del motor
    rects.append(rect_leg(g, R - 0.02, R + 0.02, -0.026, -0.018))  # soporte/rodamiento
def draw_rects(sm, rects=rects):
    for r in rects:
        poly(r)(sm)
p.ext_z(draw_rects, -0.035, 0.035)
for i, g in enumerate(GAM, 1):
    er, t = leg_frame(g)
    B = R * er
    p.axis(f"EJE_M{i}", B - 0.04 * t, B + 0.04 * t)
    p.plane3(f"PL_M{i}", [(0, 0, 0), (0, 0, 0.1), B])
info["Base"] = p.finish(MAT_AL)[1]

# ----------------------------------------------------------------- BRAZO
h = L1 / 2
p = Part("Brazo")
p.ext_z(circle(-h, 0, 0.015), -0.015, 0.015)                     # cubo del motor
p.ext_z(rect_xy(-h, h - 0.020, -0.008, 0.008), -0.006, 0.006)    # barra
p.ext_z(rect_xy(h - 0.035, h - 0.020, -0.008, 0.008), -0.015, 0.015)  # puente horquilla
p.ext_z(rect_xy(h - 0.025, h + 0.009, -0.008, 0.008), 0.009, 0.015)   # oreja +
p.ext_z(rect_xy(h - 0.025, h + 0.009, -0.008, 0.008), -0.015, -0.009)  # oreja -
p.axis("EJE_MOTOR", (-h, 0, -0.03), (-h, 0, 0.03))
p.axis("EJE_CODO", (h, 0, -0.03), (h, 0, 0.03))
info["Brazo"] = p.finish(MAT_AL)[1]

# ----------------------------------------------------------------- CRUCETA
p = Part("Cruceta")
p.ext_mid("PL_YZ", circle(0, 0, 0.003), 0.034)   # pasador eje 1 (X)
p.ext_mid("PL_XZ", circle(0, 0, 0.003), 0.022)   # pasador eje 2 (Y)
p.ext_z(rect_xy(-0.004, 0.004, -0.004, 0.004), -0.004, 0.004)  # bloque central
p.axis("EJE_1", (-0.02, 0, 0), (0.02, 0, 0))
p.axis("EJE_2", (0, -0.02, 0), (0, 0.02, 0))
info["Cruceta"] = p.finish(MAT_AC)[1]

# ----------------------------------------------------------------- ANTEBRAZO
h2 = L2 / 2
p = Part("Antebrazo")
p.ext_mid("PL_YZ", lambda sm: (sm.CreateCircleByRadius(0.0, 0.0, 0.0, 0.006),
                               sm.CreateCircleByRadius(0.0, 0.0, 0.0, 0.0045)), L2 - 0.010)  # tubo
# en PL_XZ: x_croquis = X modelo (simetrico, sin ambiguedad de signo)
p.ext_mid("PL_XZ", lambda sm: (sm.CreateCircleByRadius(-h2, 0.0, 0.0, 0.007),
                               sm.CreateCircleByRadius(h2, 0.0, 0.0, 0.007)), 0.016)          # cubos
p.axis("EJE_SUP", (-h2, -0.02, 0), (-h2, 0.02, 0))
p.axis("EJE_INF", (h2, -0.02, 0), (h2, 0.02, 0))
info["Antebrazo"] = p.finish(MAT_AL)[1]

# ----------------------------------------------------------------- PLATAFORMA
p = Part("Plataforma")
p.ext_z(circle(0, 0, 0.035), -0.005, 0.005)
lugs = []
for g in GAM:
    lugs.append(rect_leg(g, 0.025, 0.058, 0.009, 0.015))
    lugs.append(rect_leg(g, 0.025, 0.058, -0.015, -0.009))
def draw_lugs(sm, lugs=lugs):
    for r in lugs:
        poly(r)(sm)
p.ext_z(draw_lugs, -0.009, 0.009)
for i, g in enumerate(GAM, 1):
    er, t = leg_frame(g)
    P = RP * er
    p.axis(f"EJE_P{i}", P - 0.025 * t, P + 0.025 * t)
    p.plane3(f"PL_P{i}", [(0, 0, 0), (0, 0, 0.1), P])
info["Plataforma"] = p.finish(MAT_AL)[1]

# ----------------------------------------------------------------- cinematica home
print("Pose home...")
legs = []
for i, g in enumerate(GAM, 1):
    er, t = leg_frame(g)
    ez = np.array([0.0, 0.0, 1.0])
    B = R * er
    Pc = np.array([0.0, 0.0, ZH])
    P = Pc + RP * er
    a, b = R - RP, -ZH
    A_, B_, C_ = 2 * a * L1, -2 * b * L1, L2**2 - a**2 - b**2 - L1**2
    rho, phi = math.hypot(A_, B_), math.atan2(B_, A_)
    sols = [phi + s * math.acos(C_ / rho) for s in (+1, -1)]
    # brazo hacia afuera (codo con mayor radio)
    th = max(sols, key=lambda q: math.cos(q))
    th = math.atan2(math.sin(th), math.cos(th))
    E = B + L1 * (math.cos(th) * er - math.sin(th) * ez)
    d = (P - E) / np.linalg.norm(P - E)
    n = np.cross(t, d); n /= np.linalg.norm(n)
    assert abs(np.linalg.norm(P - E) - L2) < 1e-9
    legs.append(dict(i=i, g=g, er=er, t=t, B=B, E=E, P=P, d=d, n=n, theta=th))
    print(f"  pata {i}: theta = {math.degrees(th):.4f} deg   E = {np.round(E, 4)}")

mu = cv(sw.GetMathUtility)
mu._FlagAsMethod("CreateTransform")   # pywin32 dinamico: forzar llamada como metodo


def make_T(X, Y, Z, O):
    X, Y, Z = (np.asarray(v, float) / np.linalg.norm(v) for v in (X, Y, Z))
    data = list(X) + list(Y) + list(Z) + list(map(float, O)) + [1.0, 0.0, 0.0, 0.0]
    return data, mu.CreateTransform(wc.VARIANT(pythoncom.VT_ARRAY | pythoncom.VT_R8, data))


# ----------------------------------------------------------------- ENSAMBLE
print("Ensamblando...")
a = sw.NewDocument(TPL_A, 0, 0, 0)
asm_path = os.path.join(OUT, "Delta.SLDASM")
err, warn = byref_int(), byref_int()
a.Extension.SaveAs(asm_path, 0, 1, NONE, err, warn)

target = {}


def add(part, X, Y, Z, O, newname):
    comp = a.AddComponent5(os.path.join(OUT, part + ".SLDPRT"), 0, "", False, "", 0.0, 0.0, 0.0)
    if comp is None:
        raise RuntimeError(f"no se pudo insertar {part}")
    data, T = make_T(X, Y, Z, O)
    comp.Transform2 = T
    try:
        comp.Name2 = newname
    except Exception:
        pass
    target[comp.Name2] = (comp, np.array(data[:12]))
    return comp


ex, ey, ez = np.eye(3)
base = add("Base", ex, ey, ez, (0, 0, 0), "BASE")
plat = add("Plataforma", ex, ey, ez, (0, 0, ZH), "PLATAFORMA")
comps = []
for L in legs:
    i, t, d, n = L["i"], L["t"], L["d"], L["n"]
    X = (L["E"] - L["B"]) / L1
    brazo = add("Brazo", X, np.cross(t, X), t, (L["B"] + L["E"]) / 2, f"BRAZO_{i}")
    codo = add("Cruceta", t, n, np.cross(t, n), L["E"], f"CODO_{i}")
    ante = add("Antebrazo", d, n, np.cross(d, n), (L["E"] + L["P"]) / 2, f"ANTEBRAZO_{i}")
    mun = add("Cruceta", t, n, np.cross(t, n), L["P"], f"MUNECA_{i}")
    comps.append((i, brazo, codo, ante, mun))
cv(a.EditRebuild3)

# fijar la base
a.ClearSelection2(True)
base.Select4(False, NONE, False)
cv(a.FixComponent)
a.ClearSelection2(True)


def mate(c1, f1, c2, f2):
    a.ClearSelection2(True)
    e1, e2 = c1.FeatureByName(f1), c2.FeatureByName(f2)
    if e1 is None or e2 is None:
        raise RuntimeError(f"no encuentro {f1}@{c1.Name2} o {f2}@{c2.Name2}")
    e1.Select2(True, 1)
    e2.Select2(True, 1)
    st = byref_int()
    mt = a.AddMate5(0, 2, False, 0.0, 0.0, 0.0, 1.0, 1.0, 0.0, 0.0, 0.0, False, False, 0, st)
    if mt is None:
        raise RuntimeError(f"fallo relacion {f1}@{c1.Name2} - {f2}@{c2.Name2} (err {st.value})")
    a.ClearSelection2(True)


def revolute(c1, ax1, pl1, c2, ax2, pl2):
    mate(c1, ax1, c2, ax2)   # ejes coincidentes
    mate(c1, pl1, c2, pl2)   # plano perpendicular al eje, por el centro de la junta


for i, brazo, codo, ante, mun in comps:
    revolute(base, f"EJE_M{i}", f"PL_M{i}", brazo, "EJE_MOTOR", "PL_XY")
    revolute(brazo, "EJE_CODO", "PL_XY", codo, "EJE_1", "PL_YZ")
    revolute(codo, "EJE_2", "PL_XZ", ante, "EJE_SUP", "PL_XZ")
    revolute(ante, "EJE_INF", "PL_XZ", mun, "EJE_2", "PL_XZ")
    revolute(mun, "EJE_1", "PL_YZ", plat, f"EJE_P{i}", f"PL_P{i}")
cv(a.EditRebuild3)

# verificar que el solver no movio nada
maxdev = 0.0
for name, (comp, ref) in target.items():
    now = np.array(comp.Transform2.ArrayData[:12])
    dev = np.max(np.abs(now - ref))
    maxdev = max(maxdev, dev)
    if dev > 1e-6:
        print(f"  ATENCION {name}: se movio {dev:.2e}")
print(f"  desviacion maxima de la pose home tras relaciones: {maxdev:.2e}")
print("  componentes:", [c for c in target])

a.ShowNamedView2("", 7)
cv(a.ViewZoomtofit2)
err, warn = byref_int(), byref_int()
a.Extension.SaveAs(asm_path, 0, 1, NONE, err, warn)
print("Ensamble guardado:", asm_path)

out = dict(
    convenciones="Z arriba, gravedad -Z; gamma desde +X; theta>0 brazo hacia abajo; SI",
    R=R, L1=L1, L2=L2, RP=RP, ZH=ZH, gamma_deg=GAM,
    theta_home_rad=[L["theta"] for L in legs],
    theta_home_deg=[math.degrees(L["theta"]) for L in legs],
    piezas=info,
)
with open(os.path.join(OUT, "delta_parametros.json"), "w", encoding="utf-8") as fh:
    json.dump(out, fh, indent=2, ensure_ascii=False)
print("Listo.")
