---
tags: [automacion, tp, control]
archivos: "TP_CONTROL/TP_Control.m · TP_Control_simulink.slx · dinamica_RR.m · jacobiano_RR.m · graficos.m · TP___Control.pdf"
---
# TP de cursada · Control de posición, fuerza e híbrido de un RR planar
*Explicación del TP de Control 2026 (MATLAB, Simulink y Robotics Toolbox). Cada paso lleva el link a la teoría que usa.*

↑ [[00 Índice Automación Industrial|Índice]] · Teoría principal: [[T08 Control no lineal y cartesiano|T08]] · [[T09 Control de fuerza e híbrido|T09]]

> [!abstract] De qué se trata
> Un robot **RR planar** (2 eslabones de 1 m y 1 kg) se simula en MATLAB/Simulink con el toolbox de Corke. Un **único** modelo de Simulink implementa el **controlador híbrido posición/fuerza de Craig** (fig. 11.12, [[T09 Control de fuerza e híbrido#6.2 Manipulador general — esquema cartesiano completo|T09 §6.2]]) en coordenadas cartesianas. Cambiando las matrices selectoras $S$ y $S'$ se obtienen los tres casos: **2.1 posición**, **2.2 fuerza** (10 N contra una pared de 1000 N/mm) y **2.3 híbrido** (10 N mientras se desliza por la pared). Cada caso se corre con el modelo exacto y con un robot "real" cuyas masas difieren al azar (hasta ±80 %) de las que cree el controlador.

> [!info] Antes de leer
> Este TP usa casi todo el segundo parcial. Si no cursaste, conviene tener a mano [[T05 Dinámica]], [[T07 Control lineal]], [[T08 Control no lineal y cartesiano]] y [[T09 Control de fuerza e híbrido]]. Las herramientas (MATLAB, Simulink, Robotics Toolbox) están en [[T02 Cinemática directa y DH#9. Verificar un modelo|T02 §9]].

---

## 1. Qué pedía el TP

El enunciado pide controlar la punta de un brazo RR en tres situaciones que recorren, en orden, la teoría de control del segundo parcial: primero moverse por el aire (sólo posición), después apretar contra una pared (sólo fuerza), y por último las dos cosas a la vez.

| Caso | Qué hace el robot | Teoría que usa |
|---|---|---|
| 2.1 Posición | Llevar la punta de $(1,-1)$ a $(1,1)$ en línea recta | Desacoplamiento cartesiano, [[T08 Control no lineal y cartesiano#5.4 Desacoplamiento cartesiano (Jacobiano traspuesto con modelo)\|T08 §5.4]]; ganancias, [[T07 Control lineal#6.1 Cómo elegir (y justificar) las ganancias\|T07 §6.1]] |
| 2.2 Fuerza | Mantener $f_d=10$ N perpendicular a una pared de $k_e=1000$ N/mm | Control de fuerza 1 DOF y ley práctica, [[T09 Control de fuerza e híbrido#5. Control de fuerza — caso 1 DOF\|T09 §5]] |
| 2.3 Híbrido | 10 N contra la pared **mientras** se mueve a lo largo de ella | Esquema híbrido, [[T09 Control de fuerza e híbrido#6. El esquema de control híbrido\|T09 §6]]; trayectoria cúbica, [[T06 Trayectorias#2. Polinomios cúbicos en espacio articular\|T06 §2]] |
| e / f | Repetir con el modelo perturbado un 80 % | Incerteza de modelo, [[T08 Control no lineal y cartesiano#3.2 Incerteza en el modelo\|T08 §3.2]], ec. (10.25) |

---

## 2. El modelo del robot RR

### 2.1 Hipótesis

El robot tiene dos eslabones de largo $l_1=l_2=1$ m, con masas $m_1=m_2=1$ kg **concentradas en la punta** de cada eslabón (inercias propias nulas). No hay fricción, ni inercia de motores, ni reductores: el controlador comanda torque directamente en las articulaciones, así que el modelo de motor + reductor de [[T07 Control lineal#7. Modelo simplificado de una articulación rotacional|T07 §7]] no entra en las cuentas. El brazo trabaja en un plano **horizontal**, de modo que la gravedad no hace torque y $G=0$ (el enunciado no lo decía; fue una decisión justificada en el informe).

### 2.2 Parámetros DH

Con la convención modificada de Craig ([[T02 Cinemática directa y DH#6. Ejemplo resuelto brazo planar RR (el de toda la materia)|T02 §6]]):

| $i$ | $\alpha_{i-1}$ | $a_{i-1}$ | $d_i$ | $\theta_i$ |
|---|---|---|---|---|
| 1 | 0 | 0 | 0 | $\theta_1$ |
| 2 | 0 | $l_1$ | 0 | $\theta_2$ |
| T | 0 | $l_2$ | 0 | 0 |

En el código: `Link(..., 'modified')`, masa 1 con centro de masa `r = [l 0 0]` (en la punta), y la herramienta con `'tool', transl(l2,0,0)`.

### 2.3 Cinemática

La cinemática directa ([[T02 Cinemática directa y DH#6. Ejemplo resuelto brazo planar RR (el de toda la materia)|T02 §6]]) da la posición de la punta:
$$
X=\begin{bmatrix}l_1c_1+l_2c_{12}\\ l_1s_1+l_2s_{12}\end{bmatrix}
$$
La inversa ([[T03 Cinemática inversa#4. Ejemplo base RR planar (lo tenés que saber hacer de memoria)|T03 §4]]) sólo se usa para calcular la **condición inicial** (función `cin_inversa`):
$$
\theta_2=\arccos\frac{x^2+y^2-l_1^2-l_2^2}{2l_1l_2},\qquad \theta_1=\operatorname{atan2}(y,x)-\operatorname{atan2}(l_2s_2,\,l_1+l_2c_2)
$$

### 2.4 Jacobiano y su derivada (`jacobiano_RR.m`)

El Jacobiano ([[T04 Jacobiano velocidades y fuerzas#3. El Jacobiano|T04 §3]]) relaciona velocidades articulares con la velocidad de la punta, $\dot X=J\dot\theta$:
$$
J=\begin{bmatrix}-l_1s_1-l_2s_{12}&-l_2s_{12}\\l_1c_1+l_2c_{12}&l_2c_{12}\end{bmatrix}
$$
Para la dinámica cartesiana hace falta además el término $\dot J\dot\theta$, porque derivando $\dot X=J\dot\theta$:
$$
\ddot X=J\ddot\theta+\dot J\dot\theta
$$
Aunque las articulaciones no aceleren, la punta acelera si $J$ cambia (el brazo gira y "curva" el movimiento). Se separa igual que la dinámica, en un término de Coriolis ($\dot\theta_1\dot\theta_2$) y uno centrífugo ($\dot\theta_i^2$):
$$
\dot J\dot\theta=B_J\,\dot\theta_1\dot\theta_2+C_J\begin{bmatrix}\dot\theta_1^2\\\dot\theta_2^2\end{bmatrix},\qquad B_J=\begin{bmatrix}-2l_2c_{12}\\-2l_2s_{12}\end{bmatrix},\qquad C_J=\begin{bmatrix}-l_1c_1-l_2c_{12}&-l_2c_{12}\\-l_1s_1-l_2s_{12}&-l_2s_{12}\end{bmatrix}
$$

### 2.5 Dinámica articular (`dinamica_RR.m`)

Es exactamente el ejemplo de Craig con $l=m=1$ ([[T05 Dinámica#5. Ejemplo RR planar con masas en las puntas|T05 §5]]), escrito en forma de espacio de configuración ([[T08 Control no lineal y cartesiano#3.1 Detalle de implementación — forma en espacio de configuración|T08 §3.1]]):
$$
\tau=M(\theta)\ddot\theta+B(\theta)\,\dot\theta_1\dot\theta_2+C(\theta)\begin{bmatrix}\dot\theta_1^2\\\dot\theta_2^2\end{bmatrix}+G+J^TF_{ext},\qquad G=0
$$
El término $J^TF_{ext}$ es la reacción de la pared: $F_{ext}$ es la fuerza que la punta le hace a la pared, y $J^TF_{ext}$ es el torque extra que tienen que hacer los motores para sostenerla (dualidad $\tau=J^TF$, [[T04 Jacobiano velocidades y fuerzas#6. La dualidad tau igual a J traspuesta por F|T04 §6]]).

### 2.6 Dinámica cartesiana

El controlador trabaja en coordenadas de la punta, así que necesita la dinámica escrita ahí ([[T05 Dinámica#8. Dinámica en espacio cartesiano|T05 §8]], [[T08 Control no lineal y cartesiano#5.4 Desacoplamiento cartesiano (Jacobiano traspuesto con modelo)|T08 §5.4]]). Paso a paso: de $\ddot X=J\ddot\theta+\dot J\dot\theta$ despejo $\ddot\theta=J^{-1}(\ddot X-\dot J\dot\theta)$, lo reemplazo en la dinámica articular y premultiplico por $J^{-T}$:
$$
F=M_x\ddot X+V_x+G_x,\qquad M_x=J^{-T}MJ^{-1},\qquad B_x=J^{-T}(B-MJ^{-1}B_J),\qquad C_x=J^{-T}(C-MJ^{-1}C_J),\qquad G_x=0
$$
con $V_x=B_x\,\dot\theta_1\dot\theta_2+C_x[\dot\theta_1^2\ \ \dot\theta_2^2]^T$. $M_x$ es la masa que se siente al empujar la punta; depende de la pose y de la dirección.

---

## 3. La pared y la terna C

La pared es la recta $x+y=2$ (pasa por $(2,0)$ y $(0,2)$). Siguiendo [[T09 Control de fuerza e híbrido#2. Modelo de tareas parcialmente restringidas|T09 §2]], se le pega una **terna de restricción** $\{C\}$ con $\hat X_C$ **tangente** a la pared e $\hat Y_C$ **normal**, apuntando hacia la pared:
$$
\hat X_C=\tfrac1{\sqrt2}(1,-1),\qquad \hat Y_C=\hat n=\tfrac1{\sqrt2}(1,1),\qquad {}^{0}_{C}R=\frac1{\sqrt2}\begin{bmatrix}1&1\\-1&1\end{bmatrix}
$$
En la normal hay una restricción natural de posición (la punta no puede atravesar la pared), así que ahí se pide fuerza; en la tangente hay una restricción natural de fuerza (sin fricción no se puede empujar a lo largo), así que ahí se pide posición.

### 3.1 Matrices de selección en la base

En $\{C\}$ elegir es trivial: $\mathrm{diag}(s_x,s_y)$, con 1 = posición ([[T09 Control de fuerza e híbrido#6.1 Manipulador cartesiano alineado con la terna C|T09 §6.1]]). Pero el controlador trabaja en la base, así que hay que rotar la selección en tres pasos:
1. Paso el vector a $\{C\}$: ${}^Cv={}^0_CR^T\,v$ (componentes tangente y normal).
2. Filtro: $\mathrm{diag}(s_x,s_y)\,{}^Cv$.
3. Vuelvo a la base: ${}^0_CR\,(\dots)$.

> [!important] Selección en la base
> $$S={}^{0}_{C}R\;\mathrm{diag}(s_x,s_y)\;{}^{0}_{C}R^{T},\qquad S'=I-S$$
> Ej. híbrido, $\mathrm{diag}(1,0)$: $S=\tfrac12\begin{bmatrix}1&-1\\-1&1\end{bmatrix}$, $S'=\tfrac12\begin{bmatrix}1&1\\1&1\end{bmatrix}$. Es el cambio de base de una matriz, igual que en [[T01 Descripciones espaciales|T01]].

La fuerza deseada va sólo en la normal: $F_d={}^0_CR\,(0,10)^T=\tfrac{10}{\sqrt2}(1,1)$ N.

**Modelo de la pared.** Como en [[T09 Control de fuerza e híbrido#5.1 Modelo|T09 §5.1]], la pared es un **resorte**, acá **unilateral** y sin fricción: con penetración $p=\frac{x+y-2}{\sqrt2}$, la fuerza es $F_e=k_e\max(0,p)\,\hat n$, con $k_e=10^6$ N/m. Unilateral quiere decir que la pared empuja pero no tira.

---

## 4. La ley de control

![[tpc_fig01.png|640]]
*Figura 1: Esquema del controlador híbrido de posición y fuerza de Craig (fig. 11.12), que es lo que se implementó en el modelo de Simulink. (Para el oral conviene tener además una captura del modelo real, `TP_Control_simulink.slx`.)*

El controlador es la fig. 11.12 de Craig ([[T09 Control de fuerza e híbrido#6.2 Manipulador general — esquema cartesiano completo|T09 §6.2]]). Se arma en dos pisos. Primero, el servo calcula la aceleración que quiere para la punta, mezclando la ley de posición y la de fuerza con las llaves $S$ y $S'$:
$$
\ddot X^*=S\Big[\ddot X_d+k_v(\dot X_d-\dot X)+k_p(X_d-X)\Big]+S'\Big[\tfrac{k_{pf}}{k_e}(F_d-F_e)-k_{vf}\dot X\Big]
$$
Después, la parte basada en el modelo convierte esa aceleración en fuerza en la punta, y la fuerza en torques:
$$
F=\hat M_x\ddot X^*+\hat V_x+\hat G_x+S'F_d,\qquad \tau=J^TF
$$

| Pieza | Qué es | Teoría |
|---|---|---|
| 1.er corchete | **servo de posición**: **PD + feedforward** $\ddot X_d$ sobre una masa unitaria | [[T07 Control lineal#5. Control de seguimiento de trayectorias\|T07 §5]] |
| 2.º corchete | **servo de fuerza**, un **PD sobre el error de fuerza**: el error de fuerza dividido por $k_e$ es un "error de posición equivalente"; la derivada del error se reemplaza por $-k_e\dot X$ | ley práctica (11.15), [[T09 Control de fuerza e híbrido#5.4 Esquema práctico (final)\|T09 §5.4]] |
| $\hat M_x(\cdot)+\hat V_x+\hat G_x$ | parte **basada en el modelo** (desacopla y linealiza) | [[T08 Control no lineal y cartesiano#5.4 Desacoplamiento cartesiano (Jacobiano traspuesto con modelo)\|T08 §5.4]] |
| $S'F_d$ | **feedforward de fuerza** (la "opción 2", la buena frente a $f_{pert}$) | [[T09 Control de fuerza e híbrido#5.3 Qué hacemos con la perturbación\|T09 §5.3]] |
| $\tau=J^TF$ | pasar la fuerza en la punta a torques | [[T04 Jacobiano velocidades y fuerzas#6. La dualidad tau igual a J traspuesta por F\|T04 §6]] |

> [!warning] Con modelo perfecto, ¿queda una masa unitaria?
> Reemplazando la ley en la dinámica cartesiana sale $\ddot X=\ddot X^*+M_x^{-1}S'(F_d-F_e)$. **No** es exactamente una masa unitaria desacoplada: el último término acopla las direcciones mientras la fuerza todavía no llegó a $F_d$ (salvo que $M_x$ fuera diagonal en $\{C\}$, que acá no lo es). En régimen $F_e\to F_d$, ese término se anula y sí queda $\ddot X=\ddot X^*$.

Los tres casos son el mismo modelo con distinta configuración:

| | 2.1 Posición | 2.2 Fuerza | 2.3 Híbrido |
|---|---|---|---|
| $\mathrm{diag}$ en $\{C\}$ | (1,1) → $S=I$ | (0,0) → $S=0$ | (1,0) |
| Inicio | $(1,-1)$ | $(1,1)$ − 1 mm·$\hat n$ | $P_A$ − 1 mm·$\hat n$ |
| Consigna | $X_d=(1,1)$ quieta | $F_d=10\hat n$ | cúbica $P_A\to P_B$ + $F_d$ |
| Tiempo | 5 s | 0,5 s | 6 s |

---

## 5. Elección de ganancias

Con la ley particionada, cada dirección queda con una ecuación de error de segundo orden, así que elegir ganancias es elegir $\omega_n$ y $\zeta$ ([[T07 Control lineal#6.1 Cómo elegir (y justificar) las ganancias|T07 §6.1]]): $k_p=\omega_n^2$, $k_v=2\zeta\omega_n$.

### 5.1 Servo de posición en 2.1: $\zeta=1$, $\omega_n=2$ rad/s → $k_p=4$, $k_v=4$

El objetivo $(1,1)$ **está sobre la pared**: cualquier sobrepaso sería chocar contra 1000 N/mm. Por eso se eligió amortiguamiento **crítico**, la respuesta más rápida que no se pasa.

Como $x_d=x_0=1$, el error en $x$ es nulo desde el principio: con desacople perfecto ([[T08 Control no lineal y cartesiano#5.4 Desacoplamiento cartesiano (Jacobiano traspuesto con modelo)|T08 §5.4]]) la punta **no se mueve en $x$** y recorre la recta $x=1$ aunque sea un regulador sin trayectoria. La respuesta ideal en $y$, con error inicial de 2 m y amortiguamiento crítico (la solución $(c_1+c_2t)e^{-\omega_nt}$ de [[T07 Control lineal#2.1 Modelo y respuesta libre|T07 §2.1]]), es
$$
y(t)=1-2(1+2t)\,e^{-2t},
$$
que se superpone en los gráficos.

### 5.2 Servo de fuerza en 2.2: $k_{pf}=k_e=10^6$, $k_{vf}=2\sqrt{k_e+k_{pf}}\approx2828$

La derivación es la de [[T09 Control de fuerza e híbrido#5.5 Dinámica del lazo práctico y elección de ganancias de fuerza|T09 §5.5]] en la dirección normal (con $y$ = penetración): planta $m\ddot y=f-k_ey$, ley $f=m\left(\tfrac{k_{pf}}{k_e}e_f-k_{vf}\dot y\right)+f_d$, y como $\dot e_f=-k_e\dot y$:
$$
\ddot e_f+k_{vf}\dot e_f+\left(k_{pf}+\frac{k_e}{m}\right)e_f=0
$$
La pared y $k_{pf}$ son **dos resortes en paralelo**. Con $m=1$ y crítico: $\omega_n=\sqrt{2\cdot10^6}\approx1414$ rad/s.

En la pose $(1,1)$ la masa cartesiana es $M_x=\mathrm{diag}(1,2)$, así que la masa que "siente" una fuerza en la normal no es 1. De $F=M_x\ddot X$ sale $\ddot X=M_x^{-1}F$, y si $F$ va según $\hat n$, la aceleración en esa dirección es $\hat n^TM_x^{-1}\hat n\,|F|$. Con $\hat n=\tfrac1{\sqrt2}(1,1)$: $\hat n^TM_x^{-1}\hat n=\tfrac12(1+0{,}5)=0{,}75$, o sea $m_{ef}=1/0{,}75\approx1{,}33$ kg. Con ese valor queda $\zeta\approx1{,}07$, levemente sobreamortiguado: **sin sobrepaso de fuerza**, que es lo que se quería.

### 5.3 Servo de posición en 2.3: $\omega_n=10$ → $k_p=100$, $k_v=20$

Acá se eligió más rápido por tres razones:
1. Ya apoyado en la pared y moviéndose a lo largo, no hay riesgo de impacto: se puede ser más agresivo.
2. Con masas mal estimadas aparece una aceleración "no explicada" por el modelo, $\Delta a$ (el lado derecho de la ecuación (10.25), [[T08 Control no lineal y cartesiano#3.2 Incerteza en el modelo|T08 §3.2]]). Como una perturbación constante ([[T07 Control lineal#6. Rechazo de perturbaciones|T07 §6]]), deja un error de seguimiento ≈ $\Delta a/k_p$: subir $k_p$ 25 veces lo reduce en esa proporción.
3. Se establece en $5{,}8/\omega_n\approx0{,}6$ s, antes de que arranque la trayectoria (en $t=1$ s).

---

## 6. Resultados de los casos 2.1 y 2.2

### 6.1 Caso 2.1: posición (nominal)

La punta recorre la recta $x=1$ sin sobrepaso y sin tocar la pared, y se establece (2 %) en 2,92 s, cerca de los $5{,}8/\omega_n=2{,}9$ s que predice la teoría.

![[tpc_fig04.png|480]]
*Figura 2: 2.1 · Vista desde arriba: la punta recorre la recta $x=1$ sin tocar la pared.*

![[tpc_fig05.png|520]]
*Figura 3: 2.1 · Movimiento del brazo.*

> [!example]- Más gráficos del caso 2.1
> ![[tpc_fig02.png|560]]
> *2.1 · Ángulos articulares en función del tiempo.*
>
> ![[tpc_fig03.png|560]]
> *2.1 · Posición cartesiana deseada y real.*

### 6.2 Caso 2.2: fuerza

El robot arranca quieto a 1 mm de la pared, para que haya transitorio de contacto. Toca en $t\approx0{,}16$ s y llega a 10 N **sin sobrepaso ni error permanente**, como predice la ecuación del lazo de fuerza de la sección 5.2. Los ángulos "parecen" constantes porque la punta se mueve menos de 1 mm.

![[tpc_fig14.png|560]]
*Figura 4: 2.2 · Fuerza deseada y ejercida: llega a 10 N sin sobrepaso.*

![[tpc_fig13.png|640]]
*Figura 5: 2.2 · Movimiento del manipulador: vista completa y detalle de la penetración en la pared.*

> [!example]- Más gráficos del caso 2.2
> ![[tpc_fig10.png|560]]
> *2.2 · Ángulos articulares.*
>
> ![[tpc_fig11.png|560]]
> *2.2 · Posición cartesiana de la punta.*
>
> ![[tpc_fig12.png|560]]
> *2.2 · Vista desde arriba (en mm).*

Sin control de posición ($S=0$), la punta podría **deslizarse** a lo largo de la pared, porque nada la fija tangencialmente. Por eso existe el híbrido.

---

## 7. Caso 2.3 Control híbrido

### 7.1 Trayectoria

La trayectoria va sobre la pared, de $P_A=(1{,}5;\,0{,}5)$ a $P_B=(0{,}5;\,1{,}5)$ (1,41 m de recorrido), siempre entre 1,41 y 1,58 m de la base: lejos del alcance máximo de 2 m y **sin singularidades** ($\theta_2$ entre 75,5° y 90°; ver [[T04 Jacobiano velocidades y fuerzas#4. Singularidades|T04 §4]] y [[T06 Trayectorias#7.3 Problemas geométricos de las trayectorias cartesianas|T06 §7.3]]).

Es una **cúbica de reposo a reposo** en espacio cartesiano ([[T06 Trayectorias#2.2 Derivación de los coeficientes|T06 §2.2]], aplicada a $x,y$ como en [[T06 Trayectorias#7.1 Línea recta|T06 §7.1]]). Con tiempo normalizado $s=(t-t_0)/T$ recortado a $[0,1]$, $t_0=1$ s y $T=4$ s:
$$
p(s)=3s^2-2s^3,\qquad X_d=P_A+p\,(P_B-P_A),\qquad \dot X_d=\dot p\,(P_B-P_A),\qquad \ddot X_d=\ddot p\,(P_B-P_A)
$$
Posición y velocidad son continuas, pero la aceleración **salta** 0,53 m/s² al principio y al final: es el defecto típico de la cúbica ([[T06 Trayectorias#2.2 Derivación de los coeficientes|T06 §2.2, "Atención"]]); una quíntica lo evitaría ([[T06 Trayectorias#3. Polinomios de orden superior — la quíntica|T06 §3]]). Hasta $t_0$ la consigna queda en $P_A$: primero se apoya y establece la fuerza, **después** se mueve.

La selección es $S={}^0_CR\,\mathrm{diag}(1,0)\,{}^0_CR^T$: posición sólo en la tangente, fuerza en la normal.

### 7.2 Resultados (nominal)

El contacto ocurre a los 0,189 s; la fuerza se mantiene entre 9,9984 y 10,0000 N durante todo el movimiento, y el error tangencial máximo mientras se mueve es 0,022 mm. El único error notable (5,9 mm) aparece **antes** de moverse, durante la aproximación. La explicación más probable (no se analizó en el informe) es el término $M_x^{-1}S'(F_d-F_e)$ de la sección 4: mientras la fuerza sube de 0 a 10 N, empuja también en la dirección tangencial, porque $M_x$ no es diagonal en $\{C\}$.

![[tpc_fig21.png|520]]
*Figura 6: 2.3 · Vista desde arriba: trayectoria deseada y real sobre la pared.*

![[tpc_fig23.png|560]]
*Figura 7: 2.3 · Fuerza deseada y ejercida sobre la pared durante todo el movimiento.*

> [!example]- Más gráficos del caso 2.3
> ![[tpc_fig19.png|560]]
> *2.3 · Ángulos articulares.*
>
> ![[tpc_fig20.png|560]]
> *2.3 · Posición cartesiana deseada y real.*
>
> ![[tpc_fig22.png|560]]
> *2.3 · Configuraciones sucesivas del brazo.*

> [!warning] Ojo al interpretarlo
> La fuerza tangencial es exactamente 0 porque la pared se modeló **sin fricción**: no prueba que el controlador la anule, sólo que la pared no la genera.

---

## 8. Qué pasa con el modelo perturbado

`rng(1); RR_real = RR_modelo.perturb(0.8)`: `perturb(p)` del toolbox crea una copia del robot donde cada parámetro dinámico (masas, inercias) se multiplica por un factor al azar entre $1-p$ y $1+p$; `rng(1)` fija la semilla para que el azar sea repetible. Con $p=0{,}8$ salieron masas reales ≈ 0,867 y 0,200 kg, pero **el controlador sigue creyendo 1 y 1 kg**. Es exactamente la situación de la ecuación del error con incerteza de modelo ([[T08 Control no lineal y cartesiano#3.2 Incerteza en el modelo|T08 §3.2]]):
$$
\ddot E+K_v\dot E+K_pE=\hat M^{-1}\left[(M-\hat M)\ddot\Theta+(V-\hat V)+\dots\right]
$$
el desajuste $\hat M\neq M$ actúa como una perturbación.

| | Nominal | Perturbado |
|---|---|---|
| **2.1** desvío máx. de la recta $x=1$ | ≈ 0 | **33 mm** |
| **2.1** establecimiento en $y$ | 2,92 s | 3,40 s (+16 %) |
| **2.2** fuerza final / sobrepaso | 10 N / 0 % | 10 N / 0 % |
| **2.3** error tangencial en movimiento | 0,022 mm | **3,17 mm** |
| **2.3** fuerza durante el movimiento | ±0,0016 N | 9,921–10,037 N (< 1 %) |

![[tpc_fig24.png|560]]
*Figura 8: Error de posición sobre la tangente en 2.3: modelo exacto vs. perturbado.*

> [!example]- Gráficos con modelo perturbado · caso 2.1
> ![[tpc_fig06.png|560]]
> *Ángulos articulares.*
>
> ![[tpc_fig07.png|560]]
> *Posición cartesiana deseada y real.*
>
> ![[tpc_fig08.png|560]]
> *Vista desde arriba: se ve el desvío de la recta.*
>
> ![[tpc_fig09.png|560]]
> *Movimiento del brazo.*

> [!example]- Gráficos con modelo perturbado · caso 2.2
> ![[tpc_fig15.png|560]]
> *Ángulos articulares.*
>
> ![[tpc_fig16.png|560]]
> *Posición cartesiana.*
>
> ![[tpc_fig17.png|560]]
> *Vista desde arriba.*
>
> ![[tpc_fig18.png|560]]
> *Movimiento del brazo.*

> [!example]- Gráficos con modelo perturbado · caso 2.3
> ![[tpc_fig25.png|560]]
> *Ángulos articulares.*
>
> ![[tpc_fig26.png|560]]
> *Posición cartesiana deseada y real.*
>
> ![[tpc_fig27.png|560]]
> *Vista desde arriba.*
>
> ![[tpc_fig28.png|560]]
> *Movimiento del brazo.*
>
> ![[tpc_fig29.png|560]]
> *Fuerza deseada y ejercida.*

**Por qué la posición sufre y la fuerza no.**
- En **posición**, con masas mal estimadas se pierde el **desacople** ([[T08 Control no lineal y cartesiano#2.2 Torque computado|T08 §2.2]]): $\hat M_x$ ya no "cancela" la masa real, y un pedido en $y$ genera movimiento en $x$ (33 mm de desvío). La realimentación PD igual lo lleva al objetivo sin sobrepaso, como garantiza el argumento de Lyapunov de [[T08 Control no lineal y cartesiano#4.2 Ejemplo 10.6 (Krasovski–LaSalle) — por qué funcionan los robots industriales|T08 §4.2]] para un regulador.
- En **fuerza** casi no cambia: el robot se mueve muy poco y, **en reposo y en contacto, el equilibrio $F_e=F_d$ no depende de la masa** (las masas sólo importan cuando hay aceleración; el feedforward $S'F_d$ aporta la fuerza sin necesitar error, [[T09 Control de fuerza e híbrido#5.3 Qué hacemos con la perturbación|T09 §5.3]]).

> [!important] Conclusión del TP
> **Un error de modelo afecta mucho más al control de posición que al de fuerza.**

> [!question] Pregunta abierta: ¿toca la pared el caso 2.1 perturbado?
> El objetivo $(1,1)$ está sobre la pared $x+y=2$. Con 33 mm de desvío en $x$ cerca del final, conviene revisar en el gráfico XY perturbado si en algún momento $x+y>2$ (penetración). El informe no lo discute.

---

## 9. Cómo está organizado el código

```mermaid
flowchart TB
  A[TP_Control.m<br/>parámetros, ganancias, S y S', consignas] -->|sim| B[TP_Control_simulink.slx<br/>ley híbrida + robot + pared]
  B --> C[out, out_e, out_f, out_ff, out_h, out_hp]
  C --> D[graficos.m<br/>gráficos e indicadores]
  B -. usa .-> E[dinamica_RR.m: M, B, C]
  B -. usa .-> F[jacobiano_RR.m: J, B_J, C_J]
```
- `RR_modelo` es lo que cree el controlador; `RR_real` es la planta (igual o perturbada).
- Las consignas entran por bloques *From Workspace* con formato `[t, x, y]` (`consigna_constante` repite el valor en $t=0$ y $t_f$).
- La trayectoria de 2.3 se genera en el `.m` cada 1 ms.

---

## 10. Preguntas probables del oral

> [!question]- ¿Por qué $\zeta=1$ en 2.1?
> Porque el objetivo está sobre una pared rígida: un sobrepaso sería un choque con fuerzas enormes. Crítico = lo más rápido sin pasarse ([[T07 Control lineal#6.1 Cómo elegir (y justificar) las ganancias|T07 §6.1]]).

> [!question]- ¿Por qué se divide el error de fuerza por $k_e$?
> Para convertirlo en un "error de posición equivalente" ($\Delta x=\Delta f/k_e$): así el servo de fuerza tiene la misma forma que el de posición y se suma al mismo $\ddot X^*$ ([[T09 Control de fuerza e híbrido#5.2 Ley particionada|T09 §5.2]]).

> [!question]- ¿Por qué se usa $-k_{vf}\dot X$ en vez de derivar la fuerza?
> La fuerza medida es ruidosa; derivarla amplifica el ruido. Como $f_e=k_ex$, $\dot f_e=k_e\dot x$, y la velocidad se mide bien ([[T09 Control de fuerza e híbrido#5.4 Esquema práctico (final)|T09 §5.4]]).

> [!question]- ¿Para qué sirve el $+S'F_d$?
> Es el feedforward: en estado estacionario aporta la fuerza pedida sin necesitar error. Sin él, el error de fuerza ante perturbaciones sería $f_{pert}/(mk_{pf}/k_e)$ en vez de $f_{pert}/(1+mk_{pf}/k_e)$, mucho mayor con una pared rígida ([[T09 Control de fuerza e híbrido#5.3 Qué hacemos con la perturbación|T09 §5.3]]).

> [!question]- ¿Por qué $S$ no es diagonal en la base?
> Porque la pared está a 45°: las direcciones "tangente" y "normal" no coinciden con $x,y$. $S$ es diagonal en $\{C\}$ y se rota a la base con $R\,\mathrm{diag}\,R^T$ (sección 3.1).

> [!question]- ¿Qué pasaría cerca de una singularidad?
> $J^{-1}$ y $M_x=J^{-T}MJ^{-1}$ explotarían ([[T04 Jacobiano velocidades y fuerzas#4. Singularidades|T04 §4]]). Por eso se eligió una trayectoria entre 1,41 y 1,58 m de la base, lejos del brazo estirado (2 m).

> [!question]- ¿Por qué el robot arranca a 1 mm de la pared en 2.2 y 2.3?
> Para ver el transitorio de contacto (aproximación + impacto + establecimiento de la fuerza) en vez de arrancar ya apoyado. Además, con una pared tan rígida la velocidad de aproximación que impone la ley de fuerza es muy baja, así que conviene arrancar cerca ([[T09 Control de fuerza e híbrido#5.5 Dinámica del lazo práctico y elección de ganancias de fuerza|T09 §5.5]]).

> [!question]- ¿Hace falta analizar estabilidad?
> El TP no lo pide, pero con modelo exacto cada eje cumple $\ddot e+k_v\dot e+k_pe=0$, cuyos autovalores tienen parte real negativa si $k_p,k_v>0$ ([[T10 Estabilidad Lyapunov y LaSalle#1.2 Caso general — forma de Jordan|T10, Teorema 5.1]]). Y Lyapunov/LaSalle (ejemplo 10.6) explica por qué con el modelo perturbado igual llega al objetivo.
