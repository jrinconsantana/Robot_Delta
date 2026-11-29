# 2. Cinemática directa

La **cinemática directa** responde esta pregunta: si se conocen los ángulos de los tres motores $(\theta_1, \theta_2, \theta_3)$, ¿dónde está el centro de la plataforma $(x, y, z)$?

En este proyecto no es un paso opcional. En el Lagrangiano (carpeta [`4_Modelo_Dinamico`](../4_Modelo_Dinamico)) aparecen $x$, $y$ y $z$, que no son estados del robot. Hay que escribirlos en función de los ángulos, y para eso se necesita la directa.

## Contenido de la carpeta

| Archivo | Descripción |
|---|---|
| `Delta_cinematica_directa.m` | Desarrollo completo en MATLAB simbólico: restricciones $R_i$, resta de esferas, despeje por Cramer, cuadrática en $z$, derivada en el tiempo y comprobaciones numéricas. |
| `Delta_directa.m` | Resultado final $x(\theta),\ y(\theta),\ z(\theta)$, listo para usarse en otros scripts. |
| `imagenes/` | Esquemas del robot y figuras del desarrollo. |

---

## 0. Puntos de cada pata y sistema de referencia

En cada pata, $A_i$ es el **hombro** (donde está el motor), $B_i$ el **codo** y $C_i$ la **muñeca** sobre la plataforma. El brazo $l_a$ va de $A_i$ a $B_i$ (azul) y el antebrazo $l_b$ de $B_i$ a $C_i$ (naranja). El centro de la plataforma, el punto que se quiere conocer, está en $(x, y, z)$:

<p align="center">
  <img src="imagenes/vista_lateral.png" width="480" alt="Puntos A, B y C de cada pata">
</p>

Vistas desde arriba, las patas están giradas $\gamma_1 = 0°$, $\gamma_2 = 120°$ y $\gamma_3 = 240°$ respecto al eje $x$. Esos ángulos son los que aparecen en la proyección de cada pata:

<p align="center">
  <img src="imagenes/vista_superior.png" width="480" alt="Vista superior con los ángulos de cada pata">
</p>

El ángulo $\theta_i$ se mide desde la horizontal y es positivo cuando el brazo baja. En la posición de referencia (*home*) los tres motores están en $25.34°$ y la plataforma queda centrada debajo de la base:

<p align="center">
  <img src="imagenes/f01_robot_home.png" width="520" alt="Robot en la posición home">
</p>

## 1. Por qué no sirve el método del 2R

En un manipulador serial (2R) la directa sale "caminando": se conoce la dirección de cada eslabón, así que se va de la base al codo y del codo a la punta.

En el Delta eso funciona solo hasta el codo. El antebrazo tiene juntas libres en las dos puntas y puede apuntar hacia cualquier lado. Lo único que se sabe de él es que **mide $l_b$**. Entonces, de cada pata no sale una fórmula para $x$, sino una **condición**.

<p align="center">
  <img src="imagenes/directa_2R_vs_delta.png" width="850" alt="Cadena abierta 2R contra cadena cerrada Delta">
</p>

## 2. La condición de cada pata: $R_i$

El codo y la muñeca de la pata 1 están en

$$
B_1=\begin{bmatrix}f+l_a\cos\theta_1\\ 0\\ -l_a\sin\theta_1\end{bmatrix},\qquad
C_1=\begin{bmatrix}x+e\\ y\\ z\end{bmatrix}
$$

La distancia entre la muñeca y el codo debe ser $l_b$ (Pitágoras):

$$
(C_i-B_i)_x^2+(C_i-B_i)_y^2+(C_i-B_i)_z^2=l_b^2
$$

<p align="center">
  <img src="imagenes/R_lateral.png" width="850" alt="La restricción R1 vista de lado y como esfera">
</p>

Para las patas 2 y 3 los puntos se proyectan con $\cos 120° = -\tfrac12$, $\sin 120° = \tfrac{\sqrt3}{2}$ y $\sin 240° = -\tfrac{\sqrt3}{2}$ (ver la justificación gráfica en [`4_Modelo_Dinamico`](../4_Modelo_Dinamico)). Reemplazando y agrupando $f-e$, quedan las tres restricciones:

$$
R_1:\ \big(x-(f-e+l_a\cos\theta_1)\big)^2+y^2+\big(z+l_a\sin\theta_1\big)^2=l_b^2
$$

$$
R_2:\ \big(x+\tfrac12(f-e+l_a\cos\theta_2)\big)^2+\big(y-\tfrac{\sqrt3}{2}(f-e+l_a\cos\theta_2)\big)^2+\big(z+l_a\sin\theta_2\big)^2=l_b^2
$$

$$
R_3:\ \big(x+\tfrac12(f-e+l_a\cos\theta_3)\big)^2+\big(y+\tfrac{\sqrt3}{2}(f-e+l_a\cos\theta_3)\big)^2+\big(z+l_a\sin\theta_3\big)^2=l_b^2
$$

Cada $R_i$ es una **esfera de radio $l_b$** centrada en el codo, corrido una distancia $e$ hacia el centro. La plataforma está en el punto donde se cortan las tres esferas.

## 3. Intersección de las tres esferas

En 3D, cada esfera tiene radio $l_b$ y centro $S_i$ en el codo corrido. Si se conocen los tres ángulos, se conocen los tres centros, y la plataforma es el punto común de las tres esferas:

<p align="center">
  <img src="imagenes/f09_fk.png" width="520" alt="Tres esferas de radio Lb que se cortan en la plataforma">
</p>

Funciona como un GPS: si se sabe a qué distancia está un punto de tres centros conocidos, se sabe dónde está. Cortando a la altura de la plataforma, cada esfera deja un círculo y los tres pasan por un solo punto (izquierda). Pero las esferas se cortan en **dos** puntos, uno arriba y otro abajo de los codos; como el robot cuelga, se toma el de abajo (derecha):

<p align="center">
  <img src="imagenes/directa_esferas.png" width="850" alt="Las tres esferas se cortan en dos puntos: se toma el de abajo">
</p>

Desarrollando:

1. Al restar $R_1-R_2$ y $R_1-R_3$ se cancelan $x^2$, $y^2$ y $z^2$, y quedan **dos ecuaciones lineales** en $x$ y $y$.
2. Por la regla de Cramer, $x$ y $y$ se despejan en función de $z$: $\ x=x_0+m_xz,\ \ y=y_0+m_yz$.
3. Al reemplazarlas en $R_1$ queda una **cuadrática en $z$**: $\ q_az^2+q_bz+q_c=0$, cuyos coeficientes dependen solo de los ángulos.

La cuadrática tiene las dos soluciones de las esferas. Se toma la raíz negativa, la de la plataforma colgando:

$$
\boxed{\;z=\frac{-q_b-\sqrt{q_b^2-4q_aq_c}}{2q_a},\qquad x=x_0+m_xz,\qquad y=y_0+m_yz\;}
$$

## 4. Velocidad de la plataforma

Para el modelo dinámico también se necesita la velocidad. Sale por regla de la cadena, igual que en el 2R:

$$
\dot x=\frac{\partial x}{\partial\theta_1}\dot\theta_1+\frac{\partial x}{\partial\theta_2}\dot\theta_2+\frac{\partial x}{\partial\theta_3}\dot\theta_3
$$

y lo mismo para $\dot y$ y $\dot z$.

## 5. Comprobación

`Delta_cinematica_directa.m` verifica tres cosas:

| Prueba | Resultado |
|---|---|
| *Home*: $\theta_i = 0.4422$ rad en los tres motores | $(x,y,z) = (0,\ 0,\ -0.55)$ m ✔ |
| Ángulos cualesquiera $(0.30,\ 0.55,\ 0.40)$ rad | $R_1=R_2=R_3\approx0$: los tres antebrazos miden $l_b$ ✔ |
| Velocidad por fórmula contra derivada numérica | coinciden ✔ |

En la simulación multibody ([`6_Simulacion`](../6_Simulacion)) el sensor de posición también marca $(0,\ 0,\ -0.55)$ m en *home*, el mismo valor de la directa.

## Estado de esta sección

- [x] Restricciones $R_1$, $R_2$ y $R_3$
- [x] Solución cerrada por intersección de esferas
- [x] Velocidad de la plataforma (regla de la cadena)
- [x] Comprobación numérica y contra el multibody
