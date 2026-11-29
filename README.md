# Robot Delta: control por desacoplamiento de estados

Diseño, modelado y control de un **robot paralelo tipo delta** usando un **controlador por desacoplamiento de estados**.
Proyecto de Ingeniería Mecatrónica, Universidad Militar Nueva Granada (UMNG).

## Objetivo

Controlar la posición del efector final del robot delta. Para eso se desacopla la dinámica de sus articulaciones con una realimentación de estados, de modo que cada salida se pueda regular de forma independiente.

## Enfoque

1. **Cinemática:** modelos directo e inverso del robot delta.
2. **Modelo dinámico:** ecuaciones de movimiento y representación en espacio de estados.
3. **Controlador por desacoplamiento:** ley de control `u = -Kx + Fr` que hace diagonal la relación entre referencias y salidas.
4. **Simulación:** validación en MATLAB/Simulink.
5. **Implementación:** prueba en el prototipo físico.

## Estructura del repositorio

```
docs/   informes, PDFs y referencias
src/    código (MATLAB, Python, Arduino)
cad/    modelos y planos del robot
sim/    modelos de Simulink y simulaciones
media/  fotos y videos del prototipo
```

## Herramientas

MATLAB · Simulink · Python · Arduino

## Estado

🚧 En desarrollo.

## Resultados

_(Por agregar: gráficas de respuesta, comparación entre simulación y prototipo, videos.)_

## Autor

**José Alejandro Rincón Santana**, estudiante de Ingeniería Mecatrónica, UMNG
[@jrinconsantana](https://github.com/jrinconsantana)
