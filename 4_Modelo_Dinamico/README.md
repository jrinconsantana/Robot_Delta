# 4. Modelo dinámico (Euler–Lagrange) y linealización

En esta carpeta se obtienen las **ecuaciones de movimiento** del robot, es decir, cómo responden los ángulos a los torques de los motores. Se sigue el mismo procedimiento visto en clase con el manipulador 2R:

```text
Energías de cada pieza ──► Lagrangiano ──► Euler–Lagrange ──► Punto de operación ──► Linealización (A, B, C, D)
```

Los esquemas de esta sección se dibujaron a mano durante el desarrollo.

## Contenido de la carpeta

| Archivo | Descripción |
|---|---|
| `Delta_EulerLagrange.m` | Lagrangiano y ecuaciones de Euler–Lagrange en MATLAB simbólico. Las velocidades de la plataforma salen de derivar las restricciones $R_i$ en el tiempo. |
| `Delta_modelo.m` | Modelo dinámico completo, punto de operación (*home*) y matrices $A$ y $B$ linealizadas. |
| `imagenes/` | Esquemas a mano de cada pieza y respuesta en lazo abierto. |

La matriz linealizada también se calcula en [`5_Desacoplador_y_Control/Delta_jacobiano.m`](../5_Desacoplador_y_Control), que sigue con el desacoplador y el controlador.

---

## 1. Energía de cada pieza

Se calcula la energía cinética $E_K$ y potencial $E_P$ de cada pieza móvil. Las masas e inercias salen del CAD ([`1_CAD_SolidWorks`](../1_CAD_SolidWorks)).

### Brazo (eslabón 1)

El brazo gira con el motor alrededor del hombro y su centro de masa $G_1$ está a $l_{c1}$:

<p align="center">
  <img src="imagenes/cuad_brazo.png" width="700" alt="Brazo: centro de masa y proyección del codo">
</p>

$$
x_{G1}=f+l_{c1}\cos\theta_i,\qquad z_{G1}=-l_{c1}\sin\theta_i,\qquad v_{G1}^2=l_{c1}^2\dot\theta_i^2
$$

$$
E_K=\tfrac12m_1l_{c1}^2\dot\theta_i^2+\tfrac12J_1\dot\theta_i^2,\qquad E_P=-m_1\,g\,l_{c1}\sin\theta_i
$$

La **cruceta del codo** está en la punta del brazo (a $l_a$), así que su energía es análoga: $E_{Kc}=\tfrac12m_cl_a^2\dot\theta_i^2$, $E_{Pc}=-m_c\,g\,l_a\sin\theta_i$. El brazo y la cruceta tienen las mismas energías en las tres patas.

### Antebrazo (eslabón 2)

El antebrazo va del codo $B_i$ a la muñeca $C_i$, con su centro de masa en la mitad. Su velocidad es el promedio de las velocidades de las puntas, y su velocidad angular es la velocidad relativa entre ellas dividida por $l_b$.

<p align="center">
  <img src="imagenes/cuad_antebrazo1.png" width="300" alt="Antebrazo de la pata 1">
</p>

Para la pata 1, desarrollando $E_K=\tfrac12m_2v_G^2+\tfrac12J_2\omega^2$ y agrupando:

$$
E_K=\mu_1\big(\dot x^2+\dot y^2+\dot z^2+l_a^2\dot\theta_1^2\big)-\mu_2\,l_a\dot\theta_1\big(\sin\theta_1\,\dot x+\cos\theta_1\,\dot z\big)
$$

$$
E_P=\tfrac12m_2\,g\,\big(z-l_a\sin\theta_1\big),\qquad
\mu_1=\frac{m_2}{8}+\frac{J_2}{2l_b^2},\qquad \mu_2=\frac{m_2}{4}-\frac{J_2}{l_b^2}
$$

Las **patas 2 y 3** están a 120° y 240°, así que el codo y la muñeca se proyectan con $\cos120°=-\tfrac12$ y $\sin120°=\tfrac{\sqrt3}{2}$:

<p align="center">
  <img src="imagenes/cuad_antebrazo2.png" width="560" alt="Antebrazo de la pata 2 y proyección a 120 grados">
</p>

<p align="center">
  <img src="imagenes/justificacion_cos120.png" width="850" alt="De dónde salen los factores -1/2 y raíz de 3 sobre 2">
</p>

$$
B_2=\begin{bmatrix}-\frac12(f+l_a\cos\theta_2)\\[2pt] \frac{\sqrt3}{2}(f+l_a\cos\theta_2)\\[2pt] -l_a\sin\theta_2\end{bmatrix},\qquad
C_2=\begin{bmatrix}x-\frac12e\\[2pt] y+\frac{\sqrt3}{2}e\\[2pt] z\end{bmatrix}
$$

La **pata 3** está a 240°. Vista de lado, en su propio plano, es el mismo triángulo de las otras patas. Al proyectarla sobre los ejes, el ángulo interior vuelve a ser $240°-180°=60°$, pero ahora **los dos catetos van en negativo**: $\cos240°=-\tfrac12$ y $\sin240°=-\tfrac{\sqrt3}{2}$. Frente a la pata 2, solo cambia el signo en $y$:

<p align="center">
  <img src="imagenes/justificacion_cos240.png" width="850" alt="Proyección de la pata 3 a 240 grados">
</p>

$$
B_3=\begin{bmatrix}-\frac12(f+l_a\cos\theta_3)\\[2pt] -\frac{\sqrt3}{2}(f+l_a\cos\theta_3)\\[2pt] -l_a\sin\theta_3\end{bmatrix},\qquad
C_3=\begin{bmatrix}x-\frac12e\\[2pt] y-\frac{\sqrt3}{2}e\\[2pt] z\end{bmatrix}
$$

Con estos puntos, la energía del antebrazo de cada pata sale igual que en la pata 1. Solo cambian los factores de la proyección, que aparecen en el Lagrangiano.

### Plataforma

La plataforma y las tres crucetas de la muñeca solo se trasladan:

$$
E_K=\tfrac12(m_3+3m_c)\big(\dot x^2+\dot y^2+\dot z^2\big),\qquad E_P=(m_3+3m_c)\,g\,z
$$

## 2. Lagrangiano

Sumando todas las piezas, la energía cinética total queda:

$$
\begin{aligned}
E_{KT}=\;&\tfrac12I_m\big(\dot\theta_1^2+\dot\theta_2^2+\dot\theta_3^2\big)+\tfrac12M_T\big(\dot x^2+\dot y^2+\dot z^2\big)\\
&-\mu_2\,l_a\dot\theta_1\big(\sin\theta_1\,\dot x+\cos\theta_1\,\dot z\big)\\
&+\tfrac{\mu_2}{2}\,l_a\dot\theta_2\big(\sin\theta_2\,\dot x-\sqrt3\sin\theta_2\,\dot y-2\cos\theta_2\,\dot z\big)\\
&+\tfrac{\mu_2}{2}\,l_a\dot\theta_3\big(\sin\theta_3\,\dot x+\sqrt3\sin\theta_3\,\dot y-2\cos\theta_3\,\dot z\big)
\end{aligned}
$$

con $I_m=m_1l_{c1}^2+J_1+m_cl_a^2+2\mu_1l_a^2$ y $M_T=6\mu_1+m_3+3m_c$. La energía potencial total es:

$$
E_{PT}=-k_b\big(\sin\theta_1+\sin\theta_2+\sin\theta_3\big)+k_z\,z,\qquad
k_b=g\Big(m_1l_{c1}+m_cl_a+\tfrac12m_2l_a\Big),\quad k_z=g\Big(m_3+3m_c+\tfrac32m_2\Big)
$$

$$
\boxed{\;\mathcal{L}=E_{KT}-E_{PT}\;}
$$

## 3. Ecuaciones de movimiento

En $\mathcal L$ aparecen $x$, $y$ y $z$. Se reemplazan con la [cinemática directa](../2_Cinematica_Directa), y sus velocidades salen por regla de la cadena. Así $\mathcal L$ queda solo en función de $\theta_i$ y $\dot\theta_i$, y se aplica Euler–Lagrange:

$$
\frac{d}{dt}\frac{\partial\mathcal L}{\partial\dot\theta_i}-\frac{\partial\mathcal L}{\partial\theta_i}=\tau_i,\qquad i=1,2,3
$$

Desarrollando y agrupando los términos que multiplican las aceleraciones ($M_{ij}$), los del peso ($G_i$) y los de velocidad ($C_{vi}$), se llega a la **planta no lineal**:

$$
\ddot{\boldsymbol\theta}=M^{-1}\big(\boldsymbol\tau-\mathbf G-\mathbf C_v\big)
$$

El término del peso tiene dos partes: el peso del propio brazo y la parte del peso de la plataforma que carga ese motor.

$$
G_i=\frac{\partial E_{PT}}{\partial\theta_i}=-k_b\cos\theta_i+k_z\,\frac{\partial z}{\partial\theta_i}
$$

> ⚠️ **Tamaño del modelo.** Al meter la cinemática directa explícita en $\mathcal L$, cada ecuación tenía unos seis millones de caracteres y MATLAB no terminaba en más de una hora. Se resolvió así: las velocidades de la plataforma se obtuvieron derivando las restricciones $R_i$ en el tiempo, y el modelo se escribió **por partes** ($M_{ij}$, $G_i$, $C_{vi}$) con nombres cortos. Con eso el cálculo tarda segundos, y los bloques de Simulink usan esas mismas partes.

## 4. Punto de operación

En *home* la inversa da $\bar\theta_i=0.4422$ rad. Con el robot quieto ($\dot\theta_i=\ddot\theta_i=0$), el torque que lo sostiene es $\bar\tau_i=G_i(\bar\theta)$:

$$
\bar\tau_1=\bar\tau_2=\bar\tau_3=-0.6192\ \mathrm{N\,m}
$$

Casi la mitad de ese torque viene de la plataforma. Por eso **la cinemática directa era indispensable**: sin ella, el peso y la inercia de la plataforma no aparecerían en el modelo.

## 5. Linealización

Estados, entradas y salidas:

$$
\mathbf x=\begin{bmatrix}\theta_1 & \dot\theta_1 & \theta_2 & \dot\theta_2 & \theta_3 & \dot\theta_3\end{bmatrix}^T,\qquad
\mathbf u=\begin{bmatrix}\tau_1 & \tau_2 & \tau_3\end{bmatrix}^T,\qquad
\mathbf y=\begin{bmatrix}\theta_1 & \theta_2 & \theta_3\end{bmatrix}^T
$$

Como en el 2R, se linealizó con velocidades nulas ($C_{vi}=0$), usando `jacobian`. En *home*:

$$
A=\begin{bmatrix}
0&1&0&0&0&0\\ -16.30&0&4.52&0&4.52&0\\
0&0&0&1&0&0\\ 4.52&0&-16.30&0&4.52&0\\
0&0&0&0&0&1\\ 4.52&0&4.52&0&-16.30&0
\end{bmatrix},\qquad
B=\begin{bmatrix}
0&0&0\\ 36.60&11.51&11.51\\ 0&0&0\\ 11.51&36.60&11.51\\ 0&0&0\\ 11.51&11.51&36.60
\end{bmatrix}
$$

$$
C=\begin{bmatrix}1&0&0&0&0&0\\0&0&1&0&0&0\\0&0&0&0&1&0\end{bmatrix},\qquad D=0
$$

Los términos **fuera de la diagonal** en $A$ y $B$ muestran el acople: el torque de un motor también acelera a los otros dos. Esto es lo que resuelve el [desacoplador](../5_Desacoplador_y_Control).

Los polos son $\pm2.69j$ y $\pm4.56j$ (doble), todos sobre el eje imaginario porque el modelo no tiene fricción. En lazo abierto, un escalón de 0.001 N·m en $\tau_1$ hace oscilar el ángulo sin amortiguarse:

<p align="center">
  <img src="imagenes/lin_resp_lazo_abierto.png" width="600" alt="Respuesta en lazo abierto: oscilación sin amortiguar">
</p>

El periodo medido en el multibody, cerca de 2.4 s, coincide con el del modo lento calculado en *home* ($2\pi/2.69=2.33$ s).

## Estado de esta sección

- [x] Energías de brazo, crucetas, antebrazos y plataforma
- [x] Lagrangiano y ecuaciones de Euler–Lagrange
- [x] Planta no lineal $\ddot\theta=M^{-1}(\tau-G-C_v)$
- [x] Punto de operación y torque de equilibrio
- [x] Linealización en *home* (matrices $A$, $B$, $C$, $D$)
