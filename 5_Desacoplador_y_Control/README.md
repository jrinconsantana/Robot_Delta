# 5. Desacoplador de estados y control discreto

El modelo linealizado de [`4_Modelo_Dinamico`](../4_Modelo_Dinamico) muestra que los tres motores están **acoplados**: el torque de uno acelera también a los otros dos. Esta carpeta resuelve el problema en dos pasos:

```text
Planta acoplada (A, B) ──► Desacoplador Falb–Wolovich ──► 3 dobles integradores independientes ──► 1 controlador discreto C(z) por motor
```

## Contenido de la carpeta

| Archivo | Descripción |
|---|---|
| `Delta_jacobiano.m` | Modelo simplificado, matrices $A$, $B$, $C$, $D$ (sección 3), desacoplador (sección 4) y controlador discreto por asignación de polos (sección 5). |
| `imagenes/` | Diagramas de Simulink y respuestas del desacoplador y del lazo cerrado. |

---

## 1. Desacoplador por Falb–Wolovich

Se busca una realimentación de estados

$$
\boxed{\;\mathbf u=G_d\,\mathbf v-F\,\mathbf x\;}
$$

con la que cada ángulo $\theta_i$ dependa **solo** de su nueva entrada $v_i$.

### Grado relativo

Para cada salida se multiplica la fila $\mathbf c_i$ de $C$ por potencias de $A$ hasta que aparezca $B$:

$$
\mathbf c_1B=\begin{bmatrix}0&0&0\end{bmatrix},\qquad
\mathbf c_1AB=\begin{bmatrix}36.60&11.51&11.51\end{bmatrix}\neq0\ \Rightarrow\ \nu_1=2
$$

Lo mismo pasa con $\theta_2$ y $\theta_3$, así que $\nu_1=\nu_2=\nu_3=2$. Tiene sentido físico: cada ángulo necesita **dos derivadas** para ver el torque, porque el torque produce aceleración.

### Matrices $E$, $G_d$, $H$ y $F$

$E$ se arma con las filas $\mathbf c_iAB$, y como su determinante es distinto de cero, **el desacoplador existe**:

$$
E=\begin{bmatrix}36.60&11.51&11.51\\11.51&36.60&11.51\\11.51&11.51&36.60\end{bmatrix},\qquad
G_d=E^{-1}=\begin{bmatrix}0.0322&-0.0077&-0.0077\\-0.0077&0.0322&-0.0077\\-0.0077&-0.0077&0.0322\end{bmatrix}
$$

$G_d$ es la matriz de inercia $M$: convierte la aceleración pedida en torque. $H$ se arma con las filas $\mathbf c_iA^2$, y $F=G_dH$:

$$
F=\begin{bmatrix}-0.594&0&0.236&0&0.236&0\\0.236&0&-0.594&0&0.236&0\\0.236&0&0.236&0&-0.594&0\end{bmatrix}
$$

### Comprobación

Los seis polos de $A-BF$ quedan en cero: **cada canal es un doble integrador independiente**.

$$
\frac{\theta_i(s)}{v_i(s)}=\frac{1}{s^2},\qquad i=1,2,3
$$

En Simulink, con $v_1=0.5$ y sin controlador, $\theta_1$ llega a 25 rad en 10 s (que es $\tfrac12v_1t^2$), mientras $\theta_2$ y $\theta_3$ no se mueven.

<p align="center">
  <img src="imagenes/lin_desacople.png" width="850" alt="Prueba del desacoplador en Simulink">
</p>

> En Simulink, $G_d$ y $F$ no son constantes: sus bloques las recalculan en el punto de operación de cada destino.

## 2. Controlador discreto por asignación de polos

Como los tres canales quedan iguales ($1/s^2$), se diseña **un solo controlador** y se usa en los tres motores.

### Planta discreta

Con retenedor de orden cero y $t_m=0.01$ s:

$$
G(z)=\frac{t_m^2}{2}\,\frac{z^{-1}+z^{-2}}{1-2z^{-1}+z^{-2}},\qquad n_1=n_2=5\times10^{-5},\quad d_1=2,\quad d_2=1
$$

### Estructura

Para seguir una parábola el lazo debe ser **tipo 3**. La planta ya tiene dos integradores, así que el controlador aporta el tercero:

$$
C(z)=\frac{r_0+r_1z^{-1}+r_2z^{-2}}{(1-z^{-1})(1-s_0z^{-1})}
$$

### Polos deseados

Con $t_s=1$ s y $\zeta=1$ se tiene $\omega_n=\dfrac{4}{\zeta t_s}=4$ rad/s, es decir, un polo doble en $s=-4$. Pasado al plano $z$:

$$
p_{z1}=-2e^{-at_m}\cos(\omega t_m),\qquad p_{z2}=e^{-2at_m}\ \Rightarrow\ z=0.9608\ \text{(doble)}
$$

Los otros dos polos se ubican en $z=0.1$, lejos de los dominantes:

$$
P(z)=(z^2+p_{z1}z+p_{z2})(z-0.1)^2
$$

### Resultado

Igualando los coeficientes de la ecuación característica con $P(z)$ queda un sistema lineal $5\times5$. Desarrollándolo se llega a $s_0=-0.4185$, $r_0=9198.6$, $r_1=-17740.6$ y $r_2=8554.4$:

$$
\boxed{\;C(z)=\frac{9198.6z^2-17740.6z+8554.4}{z^2-0.5815z-0.4185}\;}
$$

Los polos de lazo cerrado quedan en $0.9608$ (doble) y $0.1$ (doble). Sobre el doble integrador, ante un escalón el sobrepico es de **11.6 %**.

## 3. Lazo cerrado en Simulink

Cada lazo hace lo siguiente: toma la referencia $\theta_{ie}$ que entrega la inversa, le resta el ángulo medido, la pasa por `Discrete Transfer Fcn` con $C(z)$ y un retenedor de orden cero, y entrega $v_i$ al desacoplador. En la realimentación hay un **cuantizador de $1/2^{10}$ rad** que simula la resolución de un encoder.

<p align="center">
  <img src="imagenes/lin_controladores.png" width="850" alt="Lazos de control en Simulink">
</p>

En el modelo lineal, hacia el destino $(0.10,\ 0,\ -0.55)$ m, los tres ángulos llegan a la referencia en menos de 1 s, con el sobrepico cercano al 11 % que se obtuvo en el diseño:

<p align="center">
  <img src="imagenes/lin_theta1.png" width="560" alt="Respuesta de theta 1 en lazo cerrado">
</p>

El mismo controlador se probó **sin cambios** en el modelo no lineal y en el multibody. Los resultados están en [`6_Simulacion`](../6_Simulacion).

> ⚠️ **Errores que se corrigieron en el diseño.** En la primera versión, la fila superior de la matriz del sistema no era $[1\ 0\ 0\ 0\ 0]$ y el lazo resultaba inestable. Además, $p_{z2}$ debe ser $e^{-2at_m}$ (el módulo del polo al cuadrado): con $e^{-at_m}$ los polos quedan en 0.98 y la respuesta es el doble de lenta.

## Estado de esta sección

- [x] Grado relativo de cada salida
- [x] Matrices $E$, $G_d$, $H$ y $F$ del desacoplador
- [x] Comprobación: tres dobles integradores independientes
- [x] Controlador discreto tipo 3 por asignación de polos
- [x] Lazo cerrado con cuantizador de encoder
