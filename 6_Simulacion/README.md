# 6. Simulación en Simulink y Simscape Multibody

En esta carpeta se prueba el control completo: bloque de entradas, desacoplador y los tres controladores discretos. Se montó sobre **tres plantas distintas**, de la más ideal a la más realista:

| Planta | Qué es | Para qué sirve |
|---|---|---|
| **Lineal** | $\dot{\mathbf x}=A\mathbf x+B\mathbf u$ en el punto de operación | Verificar el diseño: el desacople es exacto. |
| **No lineal** | $\ddot\theta=M^{-1}(\tau-G-C_v)$ de [`4_Modelo_Dinamico`](../4_Modelo_Dinamico) | Ver qué pasa al alejarse del punto de operación. |
| **Multibody** | Robot importado del CAD con `smimport` | Hace las veces del **robot real**: no usa ninguna de las ecuaciones anteriores. |

En las tres, el bloque de entradas recibe el destino $(x,y,z)$ y entrega los ángulos de la [inversa](../3_Cinematica_Inversa), que son la referencia de los controladores, y el torque de equilibrio de ese punto.

## Contenido de la carpeta

```text
6_Simulacion/
├── CAD/                       Exportación de SolidWorks (Simscape Multibody Link) e importación (smimport)
│   ├── Delta.xml              Árbol de cuerpos, juntas, marcos, masas e inercias
│   ├── *.STEP                 Geometría de cada pieza
│   ├── Delta.slx              Modelo tal como lo genera smimport (sin tocar)
│   ├── Delta_DataFile.m       Estructura smiData (masas, inercias, marcos)
│   └── iso_*.png              Íconos de las piezas para los bloques
├── Matlab/Bloques_Simulink/   Código de los bloques MATLAB Function
│   ├── MF_entradas.m          Destino (x,y,z) → ángulos de la inversa y torque de equilibrio
│   ├── MF_trayectoria.m       Referencia desde home: escalón, rampa o parábola
│   ├── MF_planta.m            Planta no lineal: aceleraciones a partir de torques y estados
│   ├── MF_A.m, MF_B.m         Bloques A·x y B·u del modelo lineal
│   └── MF_G.m, MF_F.m         Bloques G_d·v y F·x del desacoplador
├── Simscape/
│   ├── delta_lineal.slx       Control sobre la planta lineal
│   ├── delta_no_lineal.slx    Control sobre la planta no lineal
│   ├── Delta_organizado.slx   Control sobre el robot multibody
│   ├── GUI_Delta.m            Interfaz gráfica: destino → simulación del multibody → gráficas
│   └── paso1..paso4_*.m       Scripts que construyen Delta_organizado.slx a partir del CAD
└── imagenes/
```

> 📌 La estructura `CAD/`, `Matlab/` y `Simscape/` se dejó así a propósito. `Delta_organizado.slx` carga sus datos desde `../CAD` al abrirse, y `GUI_Delta.m` busca los bloques en `../Matlab/Bloques_Simulink`.

---

## 1. Modelo lineal

La planta es $\dot{\mathbf x}=A\mathbf x+B\mathbf u$, con $A$ y $B$ calculadas en el punto de operación que entrega el bloque de entradas. Las matrices $G$, $B$, $A$, $F$ y $C$ forman la planta con el desacoplador, y abajo están los tres lazos de control con cuantizador en la realimentación.

<p align="center">
  <img src="imagenes/lin_completo.png" width="850" alt="Modelo lineal completo">
</p>

Hacia el destino $(0.10,\ 0,\ -0.55)$ m, la inversa da $\theta_e=(0.2293,\ 0.5967,\ 0.5967)$ rad. Los tres ángulos llegan en menos de 1 s, con un sobrepico cercano al 11 %, el mismo del diseño. Los displays marcan $13.13°$, $34.2°$ y $34.2°$, frente a $13.14°$, $34.19°$ y $34.19°$ de la inversa.

## 2. Modelo no lineal

La planta es el bloque `MF_planta`, que calcula las aceleraciones con los torques y los estados reales. Cada $\ddot\theta_i$ pasa por dos integradores, y el segundo arranca en $\bar\theta=0.4422$ rad. Los controladores son **los mismos** del modelo lineal.

<p align="center">
  <img src="imagenes/nl_completo.png" width="850" alt="Modelo no lineal completo">
</p>

Como referencia se aplicaron escalones en $t=1$ s hacia el destino $(0.07,\ -0.05,\ -0.52)$ m: $z$ sube a $-0.52$ m, $x$ pasa a $0.07$ m y $y$ a $-0.05$ m. La inversa convierte ese destino en $\theta_e=(0.1878,\ 0.5633,\ 0.3502)$ rad:

<p align="center">
  <img src="imagenes/nl_steps.png" width="700" alt="Escalones de referencia en x, y, z">
</p>

La respuesta de $\theta_2$ es la que más se aleja del caso lineal. En rojo está la referencia y en azul el ángulo del modelo: durante el primer segundo el modelo pasa de su condición inicial a la referencia de arranque, y en $t=1$ s sigue el escalón hasta $0.5633$ rad:

<p align="center">
  <img src="imagenes/nl_theta2.png" width="600" alt="Respuesta de theta 2 en el modelo no lineal">
</p>

Los tres ángulos se establecen hacia $t=2.5$ s con error final nulo. Frente al lineal hay dos diferencias:
- **Mayor sobrepico** (cerca del 45 % en $\theta_2$): el modelo lineal solo es exacto cerca del punto de operación, y un escalón aleja el robot de golpe.
- **Un pico corto en sentido contrario** en el instante del escalón: el desacoplador y el torque de equilibrio cambian de golpe al nuevo punto mientras el robot sigue en el anterior.

## 3. Modelo multibody (Simscape)

### 3.1 Del CAD a Simscape

El ensamble de [`1_CAD_SolidWorks`](../1_CAD_SolidWorks) se exportó con *Simscape Multibody Link* (`Delta.xml` y los `.STEP`) y se importó con:

```matlab
[mdl, dataFile] = smimport('Delta.xml');
```

`smimport` arma el robot con las piezas, masas, inercias y juntas del CAD. Los scripts `paso1` a `paso4` automatizan el proceso:

| Script | Qué hace |
|---|---|
| `paso1_importar.m` | Ejecuta `smimport`, lista los tipos de bloque, las juntas y la gravedad, y comprueba que el mecanismo ensambla (*update diagram*). |
| `paso2_identificar_juntas.m` | Solo lectura: identifica qué cuerpos une cada junta revoluta. |
| `paso3_organizar.m` | Crea `Delta_organizado.slx`: pone la gravedad en $-Z$, da nombres claros (BASE, BRAZO_i, CODO_i, ANTEBRAZO_i, MUNECA_i, PLATAFORMA, MOTOR_i) y agrega un `Transform Sensor` para medir $(x,y,z)$ de la plataforma. |
| `paso4_iconos.m` | Pone la imagen isométrica de cada pieza en su bloque. |

<p align="center">
  <img src="imagenes/mb_robot.png" width="850" alt="Robot en Simscape Multibody">
</p>

### 3.2 Ajustes necesarios

1. **Gravedad:** `smimport` la pone por defecto en $-y$. Se cambió a $-z$, que es el eje vertical del CAD.
2. **Juntas de los motores:** se configuraron con torque como entrada y con sensado de posición y velocidad.
3. **Cero de las juntas:** el cero de cada junta en Simscape no coincide con el $\theta_i$ del modelo, así que se aplicó

$$
\theta_1=q_1-\frac{\pi}{2},\qquad \theta_2=q_2,\qquad \theta_3=q_3+\pi
$$

### 3.3 Organización del diagrama

El diagrama se ordenó por zonas comunicadas con `Goto`/`From`: entradas, controladores, desacoplador, robot y mediciones.

**Entradas.** El bloque de trayectoria (el mismo que usa la GUI) genera la referencia $(x,y,z)$ desde *home* hasta el destino. El bloque de entradas calcula con la inversa los ángulos $\theta_{ie}$ y el torque de equilibrio $\tau_{ie}$ de ese punto:

<p align="center">
  <img src="imagenes/mb_entradas.png" width="750" alt="Entradas del multibody">
</p>

**Controladores.** Son los mismos tres $C(z)$ de los otros modelos, pero ahora comparan $\theta_{ie}$ con el ángulo **medido en cada motor** del robot de Simscape, y entregan $v_i$ al desacoplador:

<p align="center">
  <img src="imagenes/mb_controladores.png" width="750" alt="Controladores del multibody">
</p>

**Desacoplador.** A cada $\theta_i$ medido se le resta $\theta_{ie}$ y se arma el vector que multiplica $F$. El resultado se resta a $G_d\mathbf v$, y a cada torque se le suma $\tau_{ie}$ antes de enviarlo al motor:

<p align="center">
  <img src="imagenes/mb_desacoplador.png" width="850" alt="Desacoplador del multibody">
</p>

### 3.4 Validación del modelo contra el multibody

Antes de controlar se comprobó que el modelo matemático se comportara como el multibody:

| Prueba | Resultado |
|---|---|
| **Equilibrio:** $\bar\tau_i=-0.6192$ N·m en *home* | El robot se movió $5\times10^{-7}$ rad en 10 s y el sensor marcó $(0,\ 0,\ -0.55)$ m. Esto valida el término del peso $G_i$ y la cinemática directa. |
| **Empujón:** 0.001 N·m en $\tau_1$ | Pico de 0.0070 rad en el modelo lineal y 0.0061 rad en el multibody, con el mismo periodo. |
| **Desacoplador solo:** $v_1=0.1$ | $\theta_1$ se movió 0.10 rad y los otros motores 0.003 rad (unas 35 veces menos). Sin controlador, la simulación diverge a los 3 s, así que hay que cerrar el lazo. |

### 3.5 Lazo cerrado

Ante un escalón hacia $(-0.10,\ -0.10,\ -0.60)$ m, los ángulos parten de *home* y llegan a la referencia con un sobrepico de alrededor del 19 %. Se establecen en menos de 1.5 s.

<p align="center">
  <img src="imagenes/mb_theta1.png" width="560" alt="Respuesta de theta 1 en el multibody">
</p>

En la gráfica, la referencia está en rojo y el ángulo medido de $\theta_1$ en azul: parte de 0.442 rad y llega a 0.889 rad.

Al final de la prueba, la zona de mediciones muestra los displays de los motores: $0.8891$, $0.7605$ y $0.3596$ rad, contra $0.8893$, $0.7606$ y $0.3595$ de la inversa. El `Transform Sensor` de la plataforma marca $(-0.09993,\ -0.09996,\ -0.6)$ m:

<p align="center">
  <img src="imagenes/mb_mediciones.png" width="650" alt="Mediciones al final de la prueba">
</p>

Así se ve el robot en esa posición final en el *Mechanics Explorer* de Simscape:

<p align="center">
  <img src="imagenes/mechanics_explorer.png" width="380" alt="Robot en el Mechanics Explorer">
</p>

## 4. Resultados: cinco destinos en el multibody

Cada destino se probó con una rampa de 2 s:

<div align="center">

| Referencia $(x,y,z)$ [m] | $\theta_e$ de la inversa [rad] | $\theta$ final [rad] | Posición final [m] | Error [mm] |
|---|---|---|---|:-:|
| $(0.05,\ -0.03,\ -0.52)$ | $(0.2256,\ 0.4834,\ 0.3537)$ | $(0.2260,\ 0.4833,\ 0.3540)$ | $(0.0499,\ -0.0299,\ -0.5201)$ | 0.11 |
| $(0.10,\ 0,\ -0.55)$ | $(0.2293,\ 0.5967,\ 0.5967)$ | $(0.2291,\ 0.5970,\ 0.5970)$ | $(0.1001,\ 0.0000,\ -0.5500)$ | 0.11 |
| $(-0.10,\ 0.10,\ -0.60)$ | $(0.8893,\ 0.3595,\ 0.7606)$ | $(0.8890,\ 0.3596,\ 0.7605)$ | $(-0.0999,\ 0.1000,\ -0.6000)$ | 0.11 |
| $(0,\ -0.12,\ -0.48)$ | $(0.2658,\ 0.5386,\ -0.0331)$ | $(0.2657,\ 0.5382,\ -0.0328)$ | $(0.0000,\ -0.1198,\ -0.4800)$ | 0.16 |
| $(0.12,\ 0.08,\ -0.63)$ | $(0.5144,\ 0.7666,\ 1.0397)$ | $(0.5142,\ 0.7670,\ 1.0398)$ | $(0.1201,\ 0.0799,\ -0.6300)$ | 0.17 |

</div>

En todos los casos el **error de posición es menor a 0.2 mm**, y la diferencia entre el ángulo de la inversa y el medido es menor a $5\times10^{-4}$ rad, del orden del cuantizador del encoder.

## 5. Interfaz gráfica (`GUI_Delta.m`)

La interfaz pide el destino $(x,y,z)$, el tipo de referencia (escalón, rampa o parábola) y el tiempo de viaje. Antes de simular, revisa con la inversa que todo el camino sea alcanzable:

<p align="center">
  <img src="imagenes/gui_entradas.png" width="300" alt="Datos de entrada de la interfaz">
</p>

Después escribe esos valores en el modelo, ejecuta `Delta_organizado.slx` y lee las señales que el modelo envía al espacio de trabajo con bloques `To Workspace`: los ángulos medidos y los de referencia:

<p align="center">
  <img src="imagenes/mb_extraccion.png" width="450" alt="Señales que el modelo envía a la interfaz">
</p>

Con esas señales grafica el resultado. Arriba se ven los ángulos y la posición medidos (color) contra la referencia (punteada); abajo, el robot en su posición final y el error de posición:

<p align="center">
  <img src="imagenes/gui_resultado.png" width="900" alt="Resultado de la interfaz gráfica">
</p>

Para el destino $(-0.10,\ -0.10,\ -0.60)$ m con escalón, los ángulos y la posición siguen a la referencia. El error de posición tiene un pico de unos 150 mm justo en el escalón (la referencia salta de golpe y el robot tarda en llegar) y termina en **0.09 mm**.

## 6. Cómo reproducir

Requisitos: MATLAB con Simulink y **Simscape Multibody**.

1. Abrir MATLAB en `6_Simulacion/Simscape`.
2. Ejecutar `GUI_Delta`, escribir un destino y presionar **SIMULAR**. También se puede abrir directamente `delta_lineal.slx`, `delta_no_lineal.slx` o `Delta_organizado.slx`.
3. Para reconstruir el modelo multibody desde el CAD, ejecutar en orden `paso1_importar.m` a `paso4_iconos.m`.

## Estado de esta sección

- [x] Control sobre la planta lineal
- [x] Control sobre la planta no lineal
- [x] Importación del CAD a Simscape Multibody y ajustes (gravedad, juntas, offsets)
- [x] Validación del modelo contra el multibody
- [x] Control sobre el multibody: error menor a 0.2 mm
- [x] Interfaz gráfica
