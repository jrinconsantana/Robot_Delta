# 3. Cinemática inversa

La **cinemática inversa** resuelve el problema contrario a la directa: se conoce la posición deseada de la plataforma $(x, y, z)$ y se buscan los ángulos de los motores $(\theta_1, \theta_2, \theta_3)$.

Es la que usa el control: el usuario pide un destino $(x, y, z)$ y el **bloque de entradas** de Simulink lo convierte, con la inversa, en las referencias de ángulo de los tres controladores (ver [`6_Simulacion`](../6_Simulacion)).

## Contenido de la carpeta

| Archivo | Descripción |
|---|---|
| `Delta_inversa.m` | Desarrollo en MATLAB simbólico: forma $P\cos\theta+Q\sin\theta=S$, comprobación del despeje, tangente del ángulo medio y prueba con números. |
| `imagenes/` | Geometría de una pata y espacio de trabajo. |

---

## 1. Idea: cada pata se resuelve por separado

En la directa hay que resolver las tres restricciones juntas. En la inversa es mucho más sencillo: **cada $R_i$ solo contiene su propio ángulo** ($R_1$ solo tiene $\theta_1$, $R_2$ solo $\theta_2$ y $R_3$ solo $\theta_3$). Por eso se despejan una por una.

<p align="center">
  <img src="imagenes/f07_ik.png" width="430" alt="Plano de la pata 1 con los puntos A, B y C">
</p>

En el plano de cada pata se ve el brazo $l_a$ del hombro $A$ al codo $B$, y el antebrazo $l_b$ del codo a la muñeca $C$. La restricción $R_i$ (el antebrazo mide $l_b$) es la misma de la [cinemática directa](../2_Cinematica_Directa).

## 2. Forma $P\cos\theta + Q\sin\theta = S$

Expandiendo cada $R_i$ y usando $\sin^2\theta_i+\cos^2\theta_i=1$, todas quedan de la misma forma:

$$
P_i\cos\theta_i+Q_i\sin\theta_i=S_i
$$

con $Q_i=2l_az$ en las tres patas y

$$
P_1=2l_a(f-e-x),\qquad S_1=l_b^2-l_a^2-(f-e-x)^2-y^2-z^2
$$

$$
P_{2,3}=l_a\big(x\mp\sqrt3\,y+2(f-e)\big),\qquad
S_{2,3}=l_b^2-l_a^2-z^2-\big(x+\tfrac{f-e}{2}\big)^2-\big(y\mp\tfrac{\sqrt3}{2}(f-e)\big)^2
$$

El signo de arriba es para la pata 2 y el de abajo para la pata 3. El script comprueba simbólicamente que $R_i-(P_i\cos\theta_i+Q_i\sin\theta_i-S_i)=0$.

## 3. Despeje con la tangente del ángulo medio

Con el cambio $t=\tan(\theta_i/2)$:

$$
\cos\theta_i=\frac{1-t^2}{1+t^2},\qquad \sin\theta_i=\frac{2t}{1+t^2}
$$

la ecuación se vuelve una cuadrática en $t$:

$$
(S_i+P_i)\,t^2-2Q_i\,t+(S_i-P_i)=0
$$

Al despejarla y tomar la solución con el brazo hacia afuera:

$$
\boxed{\;\theta_i=2\arctan\frac{Q_i+\sqrt{P_i^2+Q_i^2-S_i^2}}{S_i+P_i}\;}
$$

## 4. Alcanzabilidad y espacio de trabajo

El punto es alcanzable solo si la raíz es real en las tres patas:

$$
P_i^2+Q_i^2-S_i^2\ \ge\ 0,\qquad i=1,2,3
$$

Además se asumió que cada motor trabaja entre $-60°$ y $90°$. Con esas dos condiciones:

- Sobre el eje central, la plataforma va de $z=-0.286$ m a $z=-0.790$ m.
- A la altura de *home* ($z=-0.55$ m), el radio alcanzable es de unos 0.36 m en cualquier dirección y se reduce al subir o bajar.

<p align="center">
  <img src="imagenes/espacio_trabajo.png" width="850" alt="Espacio de trabajo del robot Delta">
</p>

Las pruebas de control se hicieron dentro del cilindro $\sqrt{x^2+y^2}\le0.15$ m, $-0.65\le z\le-0.45$ m (recuadro naranja), con margen respecto al límite. Los puntos 1 a 5 son los destinos de la tabla de resultados de [`6_Simulacion`](../6_Simulacion).

## 5. Comprobación

| Prueba | Resultado |
|---|---|
| *Home* $(0,\ 0,\ -0.55)$ m | $\theta_1=\theta_2=\theta_3=0.4422$ rad ✔ |
| Punto de la directa $(0.04724,\ -0.03602,\ -0.53883)$ m | $(0.30,\ 0.55,\ 0.40)$ rad, los mismos ángulos de los que salió ✔ |

La directa y la inversa son consistentes: ir y volver devuelve los mismos ángulos.

## Estado de esta sección

- [x] Forma $P\cos\theta+Q\sin\theta=S$ para cada pata
- [x] Solución cerrada con tangente del ángulo medio
- [x] Condición de alcanzabilidad y espacio de trabajo
- [x] Comprobación contra la cinemática directa
