---
tags: [automacion, indice]
---
# 22.90 Automación Industrial · Índice

> [!abstract] Cómo usar este apunte
> Está pensado para alguien que **no cursó la materia**. Lo que la materia da por sabido (vectores, matrices, derivadas, mecánica, sistemas de 2º orden, vocabulario de control) está explicado en recuadros **Repaso** dentro de cada nota, justo donde se usa por primera vez. Al final de este índice hay un **glosario**. Cada nota de teoría arranca con **"En una línea"** (la idea), dice qué conviene **leer antes**, sigue **paso a paso** con las figuras de los apuntes y termina con **preguntas de examen**. Los dos apuntes de TP explican qué se hizo y **enlazan a la teoría** que usa cada parte. Si algo no se entiende en un TP, hacé clic en el link y vas directo a la sección de teoría.

## El hilo de la materia
```mermaid
flowchart LR
  T01[T01 Ternas y<br/>transformaciones] --> T02[T02 Cinemática<br/>directa / DH]
  T02 --> T03[T03 Cinemática<br/>inversa]
  T02 --> T04[T04 Jacobiano]
  T04 --> T05[T05 Dinámica]
  T03 --> T06[T06 Trayectorias]
  T05 --> T07[T07 Control lineal]
  T07 --> T08[T08 Control no lineal<br/>y cartesiano]
  T08 --> T09[T09 Fuerza e híbrido]
  T10[T10 Estabilidad] -.justifica.-> T08
  T11[T11 Visión] --> TPF[TP Final]
  T06 --> TPF
  T08 --> TPF
  T08 --> TPC[TP Control]
  T09 --> TPC
```
**Primer parcial**: *describir* el robot (dónde está, qué velocidades y fuerzas transmite, qué torques necesita). **Segundo parcial**: *hacer que haga lo que queremos* (trayectoria → control → estabilidad). **Visión**: decirle al robot *dónde* están las cosas.

## Teoría
### Primer parcial
1. [[T01 Descripciones espaciales]] — ternas, rotaciones, transformación homogénea, ángulos
2. [[T02 Cinemática directa y DH]] — tabla DH, matriz de eslabón, estándar vs. modificada
3. [[T03 Cinemática inversa]] — RR planar, espacio de trabajo, Pieper, numérica
4. [[T04 Jacobiano velocidades y fuerzas]] — propagación, singularidades, $\tau=J^T\mathcal F$
5. [[T05 Dinámica]] — Newton–Euler, Lagrange, $M,V,G$, dinámica cartesiana

### Segundo parcial
6. [[T06 Trayectorias]] — cúbica, quíntica, blends, cartesiano
7. [[T07 Control lineal]] — 2º orden, **particionamiento**, ganancias, motor + reductor
8. [[T08 Control no lineal y cartesiano]] — torque computado, modelo inexacto, PD + gravedad, control cartesiano
9. [[T09 Control de fuerza e híbrido]] — restricciones, peg-in-hole, fuerza 1 GDL, $S$ y $S'$
10. [[T10 Estabilidad Lyapunov y LaSalle]] — autovalores, Lyapunov, Krasovski–LaSalle

### Visión (Rodolfo)
11. [[T11 Visión mapa]] → enlaza a tus notas [[Visión]], [[la_receta]], [[vision_funciones]]

## Correspondencia con el cronograma 2026
| Clases | Tema | Nota |
|---|---|---|
| 1–2 | Descripciones espaciales (Craig cap. 2) | [[T01 Descripciones espaciales\|T01]] |
| 3–4 | Cinemática directa, DH (cap. 3) | [[T02 Cinemática directa y DH\|T02]] |
| 5–6 | Cinemática inversa (cap. 4) | [[T03 Cinemática inversa\|T03]] |
| 7–8 | Jacobianos, singularidades, fuerzas (cap. 5) | [[T04 Jacobiano velocidades y fuerzas\|T04]] |
| 9–12 | Dinámica: Newton–Euler y Lagrange (cap. 6) | [[T05 Dinámica\|T05]] |
| 13–14 | Trayectorias (cap. 7) | [[T06 Trayectorias\|T06]] |
| 17 | Control lineal (cap. 9) | [[T07 Control lineal\|T07]] |
| 19 | Control no lineal, Lyapunov, cartesiano (cap. 10) | [[T08 Control no lineal y cartesiano\|T08]] + [[T10 Estabilidad Lyapunov y LaSalle\|T10]] |
| 23 | Control de fuerza e híbrido (cap. 11) | [[T09 Control de fuerza e híbrido\|T09]] |
| 20, 22, 24, 26, 28 | Visión (Rodolfo) | [[T11 Visión mapa\|T11]] |
| 21, 25, 27, 29–30 | Control de formaciones, RobotStudio (ABB) | sin material en la carpeta |

## Trabajos prácticos
- [[TP Control explicado]] — RR planar: posición, fuerza e híbrido en Simulink
- [[TP Final explicado]] — Dobot E6: modelo, trayectorias/control, visión y pick & place

## Plan de estudio sugerido
0. Si no cursaste: no saltees los recuadros **Repaso**; son la base que se usa después.
1. **T01 → T05** en orden (cada una usa la anterior). Hacé a mano el RR planar en T02, T03, T04 y T05: es el mismo robot en todas, y es el del TP Control.
2. **T06 → T09**: la idea que conecta todo es el **particionamiento** $f=\alpha f'+\beta$ de [[T07 Control lineal#4. Particionamiento de la ley de control|T07]]; en T08 y T09 es la misma receta con otro modelo.
3. **T10** cuando ya entendiste por qué se busca $\ddot e+k_v\dot e+k_pe=0$.
4. Los dos TPs al final, siguiendo los links hacia atrás.

> [!info] Material de origen
> Figuras y contenido de: resúmenes PDF 01–05 (primer parcial), "06 – Segundo Parcial – Marco teórico (v3)", las notas de visión de esta carpeta, Craig (*Introduction to Robotics*, 3ª ed.), el informe del TP Control y el repositorio `TPFinal_Automacion`.

## Glosario
| Término | Qué significa | Dónde se explica |
|---|---|---|
| **atan2(y, x)** | Ángulo del punto $(x,y)$ en el cuadrante correcto. | [[T03 Cinemática inversa\|T03]] (repaso §4) |
| **$c_1$, $s_{12}$** | Abreviaturas de $\cos\theta_1$, $\sin(\theta_1+\theta_2)$. | [[T01 Descripciones espaciales\|T01]] §3 |
| **Producto vectorial $a\times b$** | Vector perpendicular a los dos (mano derecha); da velocidades $\omega\times r$ y momentos $r\times F$. | [[T01 Descripciones espaciales\|T01]] (repaso §2) |
| **Torsor** | Vector de 6 componentes: velocidad lineal + angular, o fuerza + momento. | [[T04 Jacobiano velocidades y fuerzas\|T04]] §7 |
| **Manipulador** | Brazo robótico: cadena de cuerpos rígidos unidos por articulaciones. | [[T02 Cinemática directa y DH\|T02]] |
| **Eslabón / articulación** | Cuerpo rígido / unión entre eslabones (R rotacional, P prismática). | [[T02 Cinemática directa y DH\|T02]] |
| **GDL** | Grados de libertad: cuántos números independientes describen la posición. | [[T02 Cinemática directa y DH\|T02]] |
| **Terna (trama, frame)** | Tres ejes perpendiculares con un origen, pegados a un cuerpo. Se escribe $\{A\}$. | [[T01 Descripciones espaciales\|T01]] |
| **Pose** | Posición + orientación. | [[T01 Descripciones espaciales\|T01]] |
| **Configuración** | Vector de variables articulares $q$. | [[T02 Cinemática directa y DH\|T02]] |
| **Efector final / TCP** | La herramienta y su punto de trabajo. | [[T02 Cinemática directa y DH\|T02]] |
| **Espacio articular / cartesiano** | Describir todo con ángulos / con $x,y,z$ y orientación. | [[T02 Cinemática directa y DH\|T02]] |
| **Cinemática directa / inversa (IK)** | Ángulos → pose / pose → ángulos. | [[T02 Cinemática directa y DH\|T02]], [[T03 Cinemática inversa\|T03]] |
| **Espacio de trabajo** | Puntos a los que llega la herramienta. | [[T03 Cinemática inversa\|T03]] |
| **Jacobiano** | Matriz que pasa velocidades articulares a velocidad de la punta. | [[T04 Jacobiano velocidades y fuerzas\|T04]] |
| **Singularidad** | Configuración donde se pierde una dirección de movimiento. | [[T04 Jacobiano velocidades y fuerzas\|T04]] |
| **Dinámica** | Relación entre torques y movimiento. | [[T05 Dinámica\|T05]] |
| **Trayectoria / punto vía** | Camino con tiempos / punto intermedio por donde pasar. | [[T06 Trayectorias\|T06]] |
| **Planta, error, ganancia, feedforward** | Vocabulario de control. | [[T07 Control lineal\|T07]] |
| **Polos, $\omega_n$, $\zeta$** | Raíces de la ecuación característica; rapidez y amortiguamiento. | [[T07 Control lineal\|T07]] |
| **Torque computado (par calculado)** | Control que usa el modelo para cancelar inercias, gravedad y acoplamientos. | [[T08 Control no lineal y cartesiano\|T08]] |
| **Control híbrido** | Posición en unas direcciones, fuerza en otras. | [[T09 Control de fuerza e híbrido\|T09]] |
| **Compliancia** | Lo contrario de rigidez: cuánto cede algo al empujarlo. | [[T09 Control de fuerza e híbrido\|T09]] |
| **Estado / Lyapunov** | Variables que describen el sistema / método de la "energía" para probar estabilidad. | [[T10 Estabilidad Lyapunov y LaSalle\|T10]] |
