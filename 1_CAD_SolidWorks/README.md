# 1. CAD en SolidWorks

Esta carpeta contiene el diseño mecánico del robot Delta 3-RUU: las piezas (`.SLDPRT`), el ensamble completo (`.SLDASM`), las mallas `.STL` y los scripts de Python que generan y verifican el CAD a través de la API de SolidWorks.

El CAD cumple dos funciones en el proyecto:
1. Da los **parámetros geométricos y de masa** (longitudes, masas, centros de masa e inercias) que se usan en el modelo dinámico de [`4_Modelo_Dinamico`](../4_Modelo_Dinamico).
2. Se exporta a **Simscape Multibody** para obtener un modelo multicuerpo que hace las veces del robot real en [`6_Simulacion`](../6_Simulacion).

<p align="center">
  <img src="imagenes/cad_solidworks.png" width="420" alt="Robot Delta en SolidWorks">
</p>

## Contenido de la carpeta

| Elemento | Descripción |
|---|---|
| `Base.SLDPRT` | Base fija. Los tres motores van en ella, a 120° entre sí. |
| `Brazo.SLDPRT` | Brazo (eslabón 1). Va del hombro, donde está el motor, al codo. |
| `Cruceta.SLDPRT` | Cruceta de las juntas universales del codo y de la muñeca. |
| `Antebrazo.SLDPRT` | Antebrazo (eslabón 2). Une el codo con la plataforma. |
| `Plataforma.SLDPRT` | Plataforma móvil (efector final). |
| `Delta.SLDASM` | Ensamble completo en la posición *home*. |
| `STL/` | Mallas `.STL` de cada pieza. |
| `delta_parametros.json` | Geometría, masas, centros de masa e inercias que entrega SolidWorks para cada pieza. |
| `scripts/` | Automatización de SolidWorks con Python (`pywin32`). |
| `imagenes/` | Vistas del robot y de cada pieza. |

> 📌 Los archivos `.STEP` y el `.xml` que exporta *Simscape Multibody Link* están en [`6_Simulacion/CAD`](../6_Simulacion/CAD), junto al modelo de Simulink que los usa.

## Arquitectura 3-RUU

Cada una de las tres patas tiene la misma cadena cinemática:

```text
BASE ──(R, actuada)──► BRAZO ──(U: cruceta del codo)──► ANTEBRAZO ──(U: cruceta de la muñeca)──► PLATAFORMA
```

- **R:** junta rotacional actuada por el motor (ángulo $\theta_i$).
- **U:** junta universal formada por una cruceta y dos revolutas. El primer eje es paralelo al eje del motor y el segundo es perpendicular al primero y al antebrazo.

Con esta disposición la plataforma **solo se traslada** (no gira), igual que en un Delta con paralelogramos. Por eso su posición queda descrita por solo tres coordenadas $(x, y, z)$.

## Convención de ejes

- El marco mundo coincide con el de la base. El origen está en el centro de la base, en el plano de los ejes de los motores.
- $Z$ apunta hacia arriba y la gravedad va en $-Z$.
- Las patas están a $\gamma_i = 0°,\ 120°,\ 240°$, medidos desde $+X$.
- $\theta_i > 0$ cuando el brazo baja respecto a la horizontal.
- Todas las unidades están en SI (metros), igual que en la API de SolidWorks.

En la **vista lateral** se distinguen los motores sobre la base, los brazos, los antebrazos y las crucetas de las juntas universales. Aquí el robot aparece apoyado sobre su base; en funcionamiento va invertido, con la plataforma colgando de los antebrazos ($z=-0.55$ m en *home*):

<p align="center">
  <img src="imagenes/delta_vista_lateral.png" width="600" alt="Vista lateral del robot">
</p>

En la **vista en planta**, mirando a lo largo del eje $Z$, se aprecia la simetría de 120° entre las tres patas alrededor de la base circular. Esa simetría es la que da los factores $\cos120°$ y $\sin120°$ en la cinemática:

<p align="center">
  <img src="imagenes/delta_vista_planta.png" width="600" alt="Vista en planta del robot">
</p>

## Piezas

### Base (`Base.SLDPRT`)

Es la pieza fija. Lleva los tres motores a una distancia $f=0.15$ m del centro, separados 120°. Con unos 6.9 kg es la más pesada, pero no entra en el modelo dinámico porque no se mueve.

<p align="center">
  <img src="imagenes/iso_base.png" width="260" alt="Base">
</p>

### Brazo (`Brazo.SLDPRT`)

Es el eslabón 1. Va montado en el eje del motor (hombro) y llega hasta el codo, con una longitud $l_a=0.25$ m. Gira con el motor, así que su energía depende solo de $\theta_i$.

<p align="center">
  <img src="imagenes/iso_brazo.png" width="260" alt="Brazo">
</p>

### Cruceta (`Cruceta.SLDPRT`)

Es la pieza en cruz de las juntas universales. Hay seis: una en cada codo y otra en cada muñeca. Sus dos ejes perpendiculares permiten que el antebrazo apunte en cualquier dirección.

<p align="center">
  <img src="imagenes/iso_cruceta.png" width="260" alt="Cruceta">
</p>

### Antebrazo (`Antebrazo.SLDPRT`)

Es el eslabón 2. Une el codo con la plataforma y mide $l_b=0.55$ m. Es la pieza que cierra la cadena: lo único que se sabe de él es su longitud, y de ahí salen las restricciones de la cinemática.

<p align="center">
  <img src="imagenes/iso_antebrazo.png" width="260" alt="Antebrazo">
</p>

### Plataforma (`Plataforma.SLDPRT`)

Es el efector final. Las tres muñecas están a $e=0.05$ m de su centro. Solo se traslada, y su posición $(x, y, z)$ es lo que se quiere controlar.

<p align="center">
  <img src="imagenes/iso_plataforma.png" width="260" alt="Plataforma">
</p>

### Parámetros

Todas las piezas son de aluminio **6061-T6** ($\rho = 2700$ kg/m³). Los parámetros que entran al modelo dinámico salen directamente del CAD:

<div align="center">

| Símbolo | Descripción | Valor |
|---|---|---|
| $f$ | centro de la base → hombro | 0.15 m |
| $e$ | centro de la plataforma → muñeca | 0.05 m |
| $l_a$ | longitud del brazo | 0.25 m |
| $l_b$ | longitud del antebrazo | 0.55 m |
| $m_1$ | masa del brazo | 0.19580 kg |
| $l_{c1}$ | hombro → centro de masa del brazo | 0.10179 m |
| $J_1$ | inercia del brazo | 1.5601×10⁻³ kg·m² |
| $m_c$ | masa de cada cruceta | 0.01298 kg |
| $m_2$ | masa del antebrazo | 0.08519 kg |
| $J_2$ | inercia del antebrazo | 2.7418×10⁻³ kg·m² |
| $m_3$ | masa de la plataforma | 0.15404 kg |

</div>

En la posición *home* los tres motores están en $\theta_i = 0.4422$ rad (25.34°) y la plataforma queda en $(0,\ 0,\ -0.55)$ m.

## Scripts de Python (`scripts/`)

Requieren SolidWorks abierto y Python con `pywin32`, `numpy` y `matplotlib`.

| Script | Qué hace |
|---|---|
| `generar_delta_sw.py` | Genera las piezas y el ensamble del Delta por la API COM de SolidWorks a partir de los parámetros geométricos, y guarda `delta_parametros.json`. |
| `verificar_ensamble.py` | Revisa las relaciones de posición del ensamble y exporta imágenes. |
| `fotos_piezas.py` | Exporta cada pieza a STL y dibuja su vista isométrica (`iso_*.png`), que se usa como ícono de los bloques en Simulink. |

Los scripts escriben sus salidas en esta misma carpeta.

## Estado de esta sección

- [x] Diseño de piezas y ensamble 3-RUU
- [x] Parámetros de masa e inercia extraídos del CAD
- [x] Mallas STL e imágenes de cada pieza
- [x] Exportación a Simscape Multibody (ver [`6_Simulacion`](../6_Simulacion))
