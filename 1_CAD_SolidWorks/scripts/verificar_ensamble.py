"""Verifica las relaciones de posicion del ensamble Delta y exporta imagenes."""
import os
import types

import pythoncom
import win32com.client as wc

OUT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))  # carpeta cad/ del repo
cv = lambda x: x() if isinstance(x, types.MethodType) else x
NONE = wc.VARIANT(pythoncom.VT_DISPATCH, None)
sw = wc.Dispatch("SldWorks.Application")
a = cv(sw.ActiveDoc)
print("doc activo:", cv(a.GetTitle))

n, bad = 0, []
f = cv(a.FirstFeature)
while f is not None:
    if cv(f.GetTypeName2) == "MateGroup":
        s = cv(f.GetFirstSubFeature)
        while s is not None:
            n += 1
            code = s.GetErrorCode2(wc.VARIANT(pythoncom.VT_BYREF | pythoncom.VT_BOOL, False))
            if code and code != 0:
                bad.append((s.Name, code))
            s = cv(s.GetNextSubFeature)
    f = cv(f.GetNextFeature)
print(f"relaciones: {n}   con error: {bad if bad else 'ninguna'}")

for view, name in [(7, "delta_iso.png"), (1, "delta_frontal.png"), (5, "delta_superior.png")]:
    a.ShowNamedView2("", view)
    cv(a.ViewZoomtofit2)
    e, w = (wc.VARIANT(pythoncom.VT_BYREF | pythoncom.VT_I4, 0) for _ in range(2))
    ok = a.Extension.SaveAs(os.path.join(OUT, name), 0, 1, NONE, e, w)
    print(name, ok)
a.ShowNamedView2("", 7)
cv(a.ViewZoomtofit2)
