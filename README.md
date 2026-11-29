# Robot Delta 3-RUU: modelado, desacoplamiento y control discreto

Este repositorio contiene el desarrollo completo de un **robot paralelo tipo Delta 3-RUU**: el diseño mecánico en SolidWorks, la cinemática directa e inversa, el modelo dinámico por Euler–Lagrange, un **desacoplador de estados por Falb–Wolovich**, un **controlador discreto por asignación de polos** y la validación en Simulink y Simscape Multibody.

El objetivo es llevar la plataforma a una posición $(x, y, z)$ deseada. En un Delta los tres motores están acoplados a través de la plataforma: mover uno obliga a moverse a los otros dos. El desacoplador elimina ese acople para poder controlar cada motor por separado.

> Laboratorio 4 de Tópicos de Control (2026-2), Ingeniería Mecatrónica, Universidad Militar Nueva Granada (UMNG).

El robot se diseñó en SolidWorks. Tiene tres motores fijos en la base, a 120° entre sí, y cada uno mueve un brazo unido a la plataforma por un antebrazo con juntas universales:

<p align="center">
  <img src="1_CAD_SolidWorks/imagenes/delta_iso.png" width="420" alt="Robot Delta en SolidWorks">
</p>

## Resultado principal

En los cinco destinos probados en el modelo multibody, el **error de posición de la plataforma fue menor a 0.2 mm**, limitado por la resolución simulada del encoder. Gracias al desacoplador, **un solo controlador**, diseñado sobre el modelo lineal, funciona sin cambios en los tres motores y en las tres plantas: lineal, no lineal y multibody.

La interfaz gráfica resume una de esas pruebas. Se pide el destino $(-0.10,\ -0.10,\ -0.60)$ m: arriba se ven los ángulos y la posición medidos contra la referencia, y abajo el robot en su posición final y el error de posición, que termina en 0.09 mm.

<p align="center">
  <img src="6_Simulacion/imagenes/gui_resultado.png" width="85%" alt="Interfaz gráfica: el robot llega al destino con un error de 0.09 mm">
</p>

## Desarrollo por etapas

| Etapa | Qué se explica |
|---|---|
| [`1_CAD_SolidWorks`](./1_CAD_SolidWorks) | Piezas y ensamble del robot en SolidWorks, mallas STL, parámetros de masa e inercia, y scripts de Python que generan el CAD por la API de SolidWorks. |
| [`2_Cinematica_Directa`](./2_Cinematica_Directa) | Posición de la plataforma a partir de los ángulos: restricción de cada antebrazo, intersección de tres esferas y solución cerrada. |
| [`3_Cinematica_Inversa`](./3_Cinematica_Inversa) | Ángulos a partir de la posición: despeje pata por pata con la tangente del ángulo medio y espacio de trabajo. |
| [`4_Modelo_Dinamico`](./4_Modelo_Dinamico) | Energías de cada pieza (esquemas a mano), Lagrangiano, ecuaciones de Euler–Lagrange, punto de operación y linealización. |
| [`5_Desacoplador_y_Control`](./5_Desacoplador_y_Control) | Desacoplador Falb–Wolovich (matrices $E$, $G_d$, $H$, $F$) y controlador discreto tipo 3 por asignación de polos. |
| [`6_Simulacion`](./6_Simulacion) | Modelos lineal, no lineal y Simscape Multibody, validación del modelo, resultados e interfaz gráfica. |

> 📌 Cada carpeta tiene su propio `README.md`, que explica el procedimiento paso a paso con imágenes y ecuaciones.

## Flujo del proyecto

```text
CAD (1) ──► Cinemática directa e inversa (2, 3) ──► Modelo dinámico (4) ──► Desacoplador y control (5) ──► Simulación y validación (6)
```

- Los parámetros de masa e inercia del modelo dinámico (4) salen del CAD (1).
- La cinemática directa (2) es indispensable para el modelo (4): sin ella, el peso de la plataforma, casi la mitad del torque de los motores, no aparecería.
- La cinemática inversa (3) convierte el destino $(x, y, z)$ en las referencias de ángulo de los controladores.
- El multibody (6) se arma directamente desde el CAD (1) y no usa ninguna ecuación del modelo, por eso sirve como "robot real" para validar (2) a (5).

## Parámetros del robot

<div align="center">

| Parámetro | Valor |
|---|---|
| Centro de la base → hombro ($f$) | 0.15 m |
| Centro de la plataforma → muñeca ($e$) | 0.05 m |
| Brazo ($l_a$) | 0.25 m |
| Antebrazo ($l_b$) | 0.55 m |
| Posición *home* | $(0,\ 0,\ -0.55)$ m, con $\theta_i = 0.4422$ rad |

</div>

## Estado del proyecto

- [x] Diseño CAD y exportación a Simscape
- [x] Cinemática directa e inversa
- [x] Modelo dinámico por Euler–Lagrange y linealización
- [x] Desacoplador Falb–Wolovich
- [x] Control discreto por asignación de polos
- [x] Validación en modelos lineal, no lineal y multibody
- [x] Interfaz gráfica
- [ ] Implementación en un prototipo físico

## Requisitos

- **MATLAB** con Simulink, Symbolic Math Toolbox y **Simscape Multibody**.
- **SolidWorks** con el complemento *Simscape Multibody Link*, para abrir el CAD o volver a exportarlo.
- **Python** con `pywin32`, `numpy` y `matplotlib`, solo para los scripts que automatizan SolidWorks.

## Referencias

- R. Clavel, "DELTA, a fast robot with parallel geometry", *Proc. 18th Int. Symp. Industrial Robots*, 1988.
- P. L. Falb y W. A. Wolovich, "Decoupling in the design and synthesis of multivariable control systems", *IEEE Trans. Autom. Control*, vol. 12, no. 6, 1967.
- B. Siciliano, L. Sciavicco, L. Villani y G. Oriolo, *Robotics: Modelling, Planning and Control*, Springer, 2009.
- K. Ogata, *Discrete-Time Control Systems*, 2.ª ed., Prentice Hall, 1995.
- K. J. Åström y B. Wittenmark, *Computer-Controlled Systems*, 3.ª ed., Prentice Hall, 1997.

## Autor

**José Alejandro Rincón Santana** · [@jrinconsantana](https://github.com/jrinconsantana)
Estudiante de Ingeniería Mecatrónica, UMNG.
