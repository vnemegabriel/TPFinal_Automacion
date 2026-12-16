---
tags: [automacion, teoria, primer-parcial]
fuente: "Clases 3–4 · Craig cap. 3 · Resumen 02"
---
# T02 · Cinemática directa y parámetros de Denavit–Hartenberg

> [!abstract] En una línea
> **Cinemática directa**: me dan los ángulos de las articulaciones → calculo dónde queda la herramienta. Se hace poniendo una terna en cada eslabón con una regla fija (DH), describiendo cada eslabón con **4 números** y multiplicando las matrices.

← [[T01 Descripciones espaciales]] · ↑ [[00 Índice Automación Industrial|Índice]] · → [[T03 Cinemática inversa]]

> [!info] Antes de leer
> [[T01 Descripciones espaciales]] (ternas y matrices 4×4). El vocabulario de robótica está en el **Repaso** de la sección 1.

---

## 1. El robot como cadena

> [!note]+ Repaso: vocabulario básico de robótica
> | Término | Qué significa |
> |---|---|
> | **Manipulador** | Brazo robótico: cadena de cuerpos rígidos unidos por articulaciones. |
> | **Eslabón (link)** | Cada cuerpo rígido del brazo. |
> | **Articulación (joint)** | Unión entre eslabones. **R** = rotacional (gira, variable $\theta$); **P** = prismática (desliza, variable $d$). |
> | **GDL** | Grados de libertad: cuántos números independientes describen la posición del robot. En un brazo serie, el número de articulaciones. Para ubicar y orientar algo en el espacio hacen falta 6. |
> | **Pose** | Posición + orientación de un cuerpo. |
> | **Configuración** | El vector de variables articulares $q=(\theta_1,\dots,\theta_n)$. |
> | **Efector final / herramienta / TCP** | Lo que está en la punta (pinza, ventosa). TCP = *tool center point*, el punto de trabajo. |
> | **Muñeca** | Las últimas articulaciones, que orientan la herramienta. Es **esférica** si sus 3 ejes se cortan en un punto. |


![[r02_fig01.png|460]]
*Cadena cinemática abierta: eslabones unidos por articulaciones, desde la base hasta la herramienta.*


![[r02_fig02.png|420]]
*Los seis tipos de articulación. Las remarcadas (rotacional y prismática) alcanzan para modelar todas las demás.*

- **Eslabones** (links): cuerpos rígidos.
- **Articulaciones** (joints): los unen. Dos tipos alcanzan para casi todo:
  - **Rotacional (R)**: variable $\theta_i$.
  - **Prismática (P)**: variable $d_i$.
- **Cadena abierta**: base fija, punta libre (brazo industrial). Los GDL son la suma de las articulaciones.
- **Cadena cerrada**: hay lazos (Delta, Stewart). Mucho más difícil contar GDL.

**Cinemática** = movimiento sin importar las fuerzas que lo producen (eso es [[T05 Dinámica]]).

---

## 2. Los 4 parámetros DH (convención modificada de Craig)

### Idea intuitiva

![[r02_fig03.png|520]]
*Parámetros del eslabón (fijos): largo a₍ᵢ₋₁₎ medido sobre la perpendicular común entre los dos ejes, y torsión α₍ᵢ₋₁₎ = ángulo entre los ejes.*


![[r02_fig04.png|520]]
*Parámetros de la articulación: desplazamiento dᵢ a lo largo de Zᵢ y ángulo θᵢ alrededor de Zᵢ.*

Entre dos ejes de articulación consecutivos en el espacio siempre existe **una única perpendicular común** (salvo que sean paralelos). Con esa perpendicular, describir la posición relativa de dos ejes cuesta solo 2 números (distancia y ángulo entre ellos). Y para pasar de un eslabón al siguiente hacen falta otros 2 (cuánto avanzo y cuánto giro sobre el eje de la articulación). Total: **4**.

| Parámetro | Fijo / variable | Qué mide | Cómo |
|---|---|---|---|
| $a_{i-1}$ | fijo | **largo** del eslabón | distancia de $\hat Z_{i-1}$ a $\hat Z_i$ a lo largo de $\hat X_{i-1}$ |
| $\alpha_{i-1}$ | fijo | **torsión** del eslabón | ángulo de $\hat Z_{i-1}$ a $\hat Z_i$ girando sobre $\hat X_{i-1}$ |
| $d_i$ | variable si P | **desplazamiento** | distancia de $\hat X_{i-1}$ a $\hat X_i$ a lo largo de $\hat Z_i$ |
| $\theta_i$ | variable si R | **ángulo** articular | ángulo de $\hat X_{i-1}$ a $\hat X_i$ girando sobre $\hat Z_i$ |

> [!tip] Cómo recordarlo
> - Los que tienen subíndice $i-1$ ($a$, $\alpha$) se miden **sobre X**: describen **el eslabón** (su forma no cambia).
> - Los que tienen subíndice $i$ ($d$, $\theta$) se miden **sobre Z**: describen **la articulación** (uno de ellos es la variable).

### Receta para poner las ternas (eslabones intermedios)
1. $\hat Z_i$ = **eje de la articulación $i$** (sobre el que gira o desliza).
2. Busco la perpendicular común entre $\hat Z_i$ y $\hat Z_{i+1}$. El **origen** de $\{i\}$ va donde esa perpendicular corta a $\hat Z_i$.
3. $\hat X_i$ apunta **a lo largo de esa perpendicular**, de $i$ hacia $i+1$.
   - Si los ejes se cortan ($a_i=0$): $\hat X_i$ perpendicular al plano que forman (dos sentidos posibles).
   - Si son paralelos: hay libertad para elegir el origen; elijo el que anule más $d$.
4. $\hat Y_i$ completa la terna derecha ($\hat Y=\hat Z\times\hat X$).
5. Extremos (donde la receta no alcanza, porque falta el eje anterior o el siguiente):
   - **Primera terna $\{0\}$** (base): se elige igual a $\{1\}$ cuando la primera variable vale 0. Así $a_0=0$, $\alpha_0=0$ y la tabla arranca limpia.
   - **Última terna $\{n\}$**: $\hat Z_n$ va sobre el último eje y $\hat X_n$ se elige alineado con $\hat X_{n-1}$ cuando $\theta_n=0$. Eso hace que, si se escribiera una fila más, tendría $a_n=0$ y $\alpha_n=0$: todo lo que hay más allá (el largo de la herramienta) se describe con la transformación de herramienta ${}^{n}_{T}T$, no con la tabla.

> [!note] La asignación no es única
> Dos personas pueden armar tablas distintas para el mismo robot y ambas estar bien (sentidos de Z, sentido de X cuando los ejes se cortan, origen con ejes paralelos). Lo que tiene que dar igual es la **cinemática directa final**.

---

## 3. La matriz de un eslabón

![[r02_fig05.png|600]]
*Las cuatro transformaciones elementales que llevan de {i−1} a {i}, pasando por ternas intermedias {R}, {Q}, {P}.*

Ir de $\{i-1\}$ a $\{i\}$ = 4 movimientos elementales, **en este orden**:
1. Girar $\alpha_{i-1}$ alrededor de $\hat X_{i-1}$ → terna intermedia $\{R\}$ (en la figura)
2. Avanzar $a_{i-1}$ sobre $\hat X$ → terna $\{Q\}$
3. Girar $\theta_i$ alrededor de $\hat Z_i$ → terna $\{P\}$
4. Avanzar $d_i$ sobre $\hat Z$ → llegué a $\{i\}$

Cada movimiento es una matriz 4×4: $R_X$, $R_Z$ son las rotaciones de [[T01 Descripciones espaciales#Rotaciones elementales|T01]] puestas en una homogénea sin traslación, y $D_X(a)$, $D_Z(d)$ son **traslaciones puras** (identidad con $a$ o $d$ en la última columna, en la fila de x o de z). Como cada movimiento es respecto de la terna que ya se movió, se multiplican de izquierda a derecha en el orden en que se hacen.

$$
{}^{i-1}_{\;\;i}T = R_X(\alpha_{i-1})\,D_X(a_{i-1})\,R_Z(\theta_i)\,D_Z(d_i)
$$
Multiplicando:
$$
{}^{i-1}_{\;\;i}T=\begin{bmatrix}
c\theta_i & -s\theta_i & 0 & a_{i-1}\\
s\theta_i\,c\alpha_{i-1} & c\theta_i\,c\alpha_{i-1} & -s\alpha_{i-1} & -s\alpha_{i-1}\,d_i\\
s\theta_i\,s\alpha_{i-1} & c\theta_i\,s\alpha_{i-1} & c\alpha_{i-1} & c\alpha_{i-1}\,d_i\\
0&0&0&1\end{bmatrix}
$$
> [!tip] Esta matriz hay que saber armarla
> Si no te acordás, reconstruila con los 4 pasos. Chequeo rápido: si $\alpha=0$, queda una rotación en Z con el origen corrido $(a, 0, d)$.

### Cinemática directa completa
$$
{}^{0}_{n}T = {}^{0}_{1}T\;{}^{1}_{2}T\cdots{}^{n-1}_{\;\;n}T
$$
Y si hay herramienta: ${}^{0}_{T}T = {}^{0}_{n}T\;{}^{n}_{T}T$.

---

## 4. DH estándar vs. modificada (¡importante para el TP Final!)

> [!note]+ Repaso: Robotics Toolbox y URDF
> - **Robotics Toolbox (Peter Corke)**: librería de MATLAB (y Python) para robots. Con `Link` se define cada fila de la tabla DH y con `SerialLink` se arma el robot. La tabla de la sección 9 resume las funciones que aparecen en los TPs.
> - **URDF**: archivo estándar (XML) que publica el fabricante con la geometría, masas e inercias del robot. MATLAB lo lee con `importrobot`.

Hay **dos convenciones** y el Robotics Toolbox acepta las dos:

| | **Modificada (Craig)** | **Estándar (Denavit–Hartenberg / Paul)** |
|---|---|---|
| Terna $\{i\}$ pegada a | el eje de la articulación $i$ (su entrada) | el eje de la articulación $i+1$ (su salida) |
| Orden | $R_X(\alpha_{i-1})D_X(a_{i-1})R_Z(\theta_i)D_Z(d_i)$ | $R_Z(\theta_i)D_Z(d_i)D_X(a_i)R_X(\alpha_i)$ |
| En RTB | `Link(..., 'modified')` | `Link(...)` (por defecto) |

Matriz estándar:
$$
T_i=\begin{bmatrix}c\theta_i & -s\theta_i c\alpha_i & s\theta_i s\alpha_i & a_i c\theta_i\\ s\theta_i & c\theta_i c\alpha_i & -c\theta_i s\alpha_i & a_i s\theta_i\\ 0 & s\alpha_i & c\alpha_i & d_i\\ 0&0&0&1\end{bmatrix}
$$
- En el [[TP Control explicado|TP Control]] se usó la **modificada** (`'modified'`).
- En el [[TP Final explicado|TP Final]] el modelo del Dobot está en **estándar** (sacado del URDF oficial, el archivo del fabricante con las medidas del robot). Si en el oral te preguntan por qué la tabla del E6 "no se parece" a las de Craig, es por esto: cambia dónde se ubica cada terna y el orden de los 4 movimientos, no el robot.

### El "offset"
A veces el cero mecánico del robot no coincide con el $\theta=0$ de DH. El **offset** se suma: $\theta_{DH} = q + \text{offset}$. En el Dobot hay offsets de $\pm\pi/2$ en J1, J2 y J4.

### El "link bogus"
Para que el toolbox **dibuje** el último eslabón, a veces se agrega una fila extra a la tabla que no es una articulación real (solo le da largo). Es un truco de visualización: no suma GDL. Una alternativa que hace lo mismo sin fila extra es declarar el largo como **herramienta**: en el TP Control se usó `'tool', transl(l2,0,0)`.

---

## 5. Los tres espacios
```mermaid
flowchart LR
  A[Espacio de actuador<br/>lo que mueven los motores] <--> B[Espacio articular<br/>θ1…θn]
  B -- cinemática directa --> C[Espacio cartesiano<br/>posición + orientación de la herramienta]
  C -- cinemática inversa --> B
```
- **Articular** (joint space): el vector $q=(\theta_1,\dots,\theta_n)$.
- **Cartesiano** (task/operational space): $x,y,z$ + orientación de la herramienta.
- **Actuador**: lo que de verdad se comanda (p. ej. en la muñeca del PUMA los motores 4–5–6 están acoplados por engranajes; en un dron son los empujes de los rotores). Necesita su propia transformación.

> [!example]- Ejemplo de la clase: actuadores de un cuadricóptero
> Lo que se quiere controlar es el empuje total $T$ y los tres momentos $\tau_x,\tau_y,\tau_z$; lo que se comanda son los empujes $F_1..F_4$ de cada rotor. Con los rotores en cruz a distancia $L$ del centro (la numeración y los signos dependen de cómo estén ubicados y del sentido de giro de cada hélice):
> $T=F_1+F_2+F_3+F_4$, $\tau_x=L(-F_1+F_2+F_3-F_4)$, $\tau_y=L(F_1-F_2+F_3-F_4)$, $\tau_z=\gamma(F_1+F_2-F_3-F_4)$.
> $\tau_z$ sale del **par de arrastre** de cada hélice: empuje y par crecen los dos con el cuadrado de las vueltas, $F=k_Tn^2$ y $Q=k_Mn^2$, así que $Q=\gamma F$ con $\gamma=k_M/k_T$.
> Con 6 rotores (hexarrotor) son 4 ecuaciones y 6 incógnitas: infinitas soluciones. Se elige, por ejemplo, la de **mínima norma** (la que usa menos empuje en total; se calcula con la pseudoinversa, vía SVD). Eso es **asignación de actuadores**.

---

## 6. Ejemplo resuelto brazo planar RR (el de toda la materia)

> [!note]+ Repaso: notación trigonométrica
> - La materia abrevia: $c_1=\cos\theta_1$, $s_1=\sin\theta_1$, $c_{12}=\cos(\theta_1+\theta_2)$, $s_{12}=\sin(\theta_1+\theta_2)$.
> - Suma de ángulos: $\cos(a+b)=\cos a\cos b-\sin a\sin b$, $\sin(a+b)=\sin a\cos b+\cos a\sin b$. Al multiplicar matrices de rotación en Z aparecen estas combinaciones y se agrupan como $c_{12}$, $s_{12}$.
> - $\cos^2+\sin^2=1$.


![[r02_fig07.png|600]]
*Un brazo planar (aquí RRR, tres ejes paralelos) cargado en el Robotics Toolbox: vista 3D y vista desde arriba.*

Dos rotacionales con ejes paralelos (perpendiculares al plano), largos $L_1, L_2$.

**Tabla (modificada):**
| $i$ | $\alpha_{i-1}$ | $a_{i-1}$ | $d_i$ | $\theta_i$ |
|---|---|---|---|---|
| 1 | 0 | 0 | 0 | $\theta_1$ |
| 2 | 0 | $L_1$ | 0 | $\theta_2$ |
| T (herramienta) | 0 | $L_2$ | 0 | 0 |

**Producto paso a paso** (cada fila de la tabla en la matriz de la sección 3, con $\alpha=0$ → $c\alpha=1$, $s\alpha=0$):
$$
{}^{0}_{1}T=\begin{bmatrix}c_1&-s_1&0&0\\s_1&c_1&0&0\\0&0&1&0\\0&0&0&1\end{bmatrix},\quad
{}^{1}_{2}T=\begin{bmatrix}c_2&-s_2&0&L_1\\s_2&c_2&0&0\\0&0&1&0\\0&0&0&1\end{bmatrix},\quad
{}^{2}_{T}T=\begin{bmatrix}1&0&0&L_2\\0&1&0&0\\0&0&1&0\\0&0&0&1\end{bmatrix}
$$
Primer producto (el bloque de rotación da $R_Z(\theta_1)R_Z(\theta_2)=R_Z(\theta_1+\theta_2)$ por las fórmulas de suma de ángulos del repaso):
$$
{}^{0}_{2}T={}^{0}_{1}T\,{}^{1}_{2}T=\begin{bmatrix}c_{12}&-s_{12}&0&L_1c_1\\s_{12}&c_{12}&0&L_1s_1\\0&0&1&0\\0&0&0&1\end{bmatrix}
$$
(la última columna es el codo: la primera matriz gira el punto $(L_1,0,0)$). Segundo producto: la herramienta suma $L_2$ a lo largo del $\hat X_2$, que en la base es la primera columna $(c_{12},s_{12},0)$:
$$
{}^{0}_{T}T=\begin{bmatrix}c_{12}&-s_{12}&0&L_1c_1+L_2c_{12}\\s_{12}&c_{12}&0&L_1s_1+L_2s_{12}\\0&0&1&0\\0&0&0&1\end{bmatrix}
$$

Resultado (posición de la punta):
$$
x = L_1 c_1 + L_2 c_{12},\qquad y = L_1 s_1 + L_2 s_{12}
$$
con $c_{12}=\cos(\theta_1+\theta_2)$. Orientación: $\phi=\theta_1+\theta_2$.

> [!tip] Intuición
> Cada eslabón es una flecha. La primera apunta con ángulo $\theta_1$; la segunda con ángulo **acumulado** $\theta_1+\theta_2$ (porque va montada sobre la primera). La punta es la suma de flechas.

Este es exactamente el robot del [[TP Control explicado|TP Control]] con $L_1=L_2=1$ m.

---

## 7. Ternas estándar y cómo se encadenan

![[r02_fig06.png|520]]
*Las cinco ternas estándar sobre un manipulador y su entorno (Craig fig. 3.27).*

$$
{}^{S}_{T}T = \left({}^{B}_{S}T\right)^{-1}\;{}^{B}_{W}T\;{}^{W}_{T}T
$$
- ${}^{B}_{W}T$: lo que da la cinemática directa del brazo.
- ${}^{W}_{T}T$: la herramienta montada (dato).
- ${}^{B}_{S}T$: dónde está la estación respecto del robot (dato, se calibra).

En el TP Final, la herramienta es la ventosa: `robot.tool = transl(0,0,65)` (65 mm sobre $\hat Z_6$), y la relación estación–robot (plancha → robot) se obtiene **midiendo** 4 puntos con la ventosa.

---

## 8. Ejemplo industrial el PUMA 560
El ejemplo clásico de Craig: un robot de 6 rotacionales con **muñeca esférica** (ejes 4, 5 y 6 se cortan en un punto). Sirve para practicar la receta de la sección 2 en 3D.

![[r02_fig08.png|420]]
*PUMA 560: ternas {1} a {4} y las cotas a₂ (largo del brazo) y d₃ (corrimiento lateral) (Craig fig. 3.18).*

![[r02_fig09.png|560]]
*Antebrazo y muñeca: ternas {3} a {6} con las cotas a₃ y d₄ (Craig fig. 3.19).*

| $i$ | $\alpha_{i-1}$ | $a_{i-1}$ | $d_i$ | $\theta_i$ |
|---|---|---|---|---|
| 1 | 0 | 0 | 0 | $\theta_1$ |
| 2 | $-90^\circ$ | 0 | 0 | $\theta_2$ |
| 3 | 0 | $a_2$ | $d_3$ | $\theta_3$ |
| 4 | $-90^\circ$ | $a_3$ | $d_4$ | $\theta_4$ |
| 5 | $90^\circ$ | 0 | 0 | $\theta_5$ |
| 6 | $-90^\circ$ | 0 | 0 | $\theta_6$ |

Cómo sale, fila por fila (mirando las figuras):
- **Fila 1**: $\{0\}=\{1\}$ con $\theta_1=0$ (regla de los extremos) → todo 0 salvo $\theta_1$.
- **Fila 2**: el eje 2 (hombro) es horizontal y corta al eje 1 (vertical): $a_1=0$ y entre ellos hay 90°. El signo $-90^\circ$ sale de girar $\hat Z_1$ hasta $\hat Z_2$ alrededor de $\hat X_1$ con la regla de la mano derecha, con los sentidos de Z elegidos en la figura.
- **Fila 3**: ejes 2 y 3 paralelos → $\alpha_2=0$; la perpendicular común es el brazo → $a_2$; el antebrazo está corrido lateralmente $d_3$ a lo largo de $\hat Z_3$.
- **Fila 4**: el eje 4 (a lo largo del antebrazo) es perpendicular al 3 → $-90^\circ$; $a_3$ es el pequeño escalón entre ejes y $d_4$ el largo del antebrazo hasta la muñeca.
- **Filas 5 y 6**: los ejes 4, 5 y 6 se cortan en un punto (muñeca esférica) → $a=d=0$; cada uno es perpendicular al anterior → $\pm90^\circ$.

Regla general: **$\alpha=\pm90^\circ$ cada vez que un eje es perpendicular al anterior** y 0 si son paralelos; el signo depende de los sentidos elegidos para los Z.

## 9. Verificar un modelo

> [!note]+ Repaso: funciones del Robotics Toolbox que usan los TPs
> | Función | Qué hace | Teoría |
> |---|---|---|
> | `Link`, `SerialLink` | definir el robot con su tabla DH | esta nota |
> | `fkine(q)` | cinemática directa | esta nota |
> | `ikine(T)` | cinemática inversa numérica | [[T03 Cinemática inversa]] |
> | `jacob0(q)` | Jacobiano en la base | [[T04 Jacobiano velocidades y fuerzas]] |
> | `rne(q,qd,qdd)` | torques necesarios (Newton–Euler) | [[T05 Dinámica]] |
> | `accel(q,qd,tau)` | aceleración que producen unos torques (para simular) | [[T05 Dinámica]] |
> | `jtraj`, `ctraj` | trayectorias en espacio articular y cartesiano | [[T06 Trayectorias]] |
> | `perturb(p)` | copia del robot con las masas cambiadas al azar | [[T08 Control no lineal y cartesiano]] |
>
> **Simulink** es la parte de MATLAB que simula sistemas armados con bloques (como los diagramas de [[T07 Control lineal]]).

Recomendación de la cátedra: cargar la tabla en el toolbox y **mover una articulación por vez**, mirando si el movimiento es el esperado. En el TP Final además se comparó la directa del modelo DH contra el URDF oficial y contra el propio robot (`PositiveKin` es el comando del Dobot que devuelve su cinemática directa; se pidió con $q=0$).

## 10. Ejercicio resuelto
**Enunciado.** (a) Armar la tabla DH (modificada) del planar RRR de la figura de la sección 6, con eslabones $L_1, L_2, L_3$. (b) Para el RR con $l_1=l_2=1$ m, $\theta_1=30^\circ$, $\theta_2=60^\circ$, calcular dónde queda la punta. (c) Tabla de un robot con una prismática: el RP de [[T05 Dinámica#7. Euler–Lagrange (el camino por energías)|T05]] (gira en un plano y estira el brazo).

**(a) Paso a paso con la receta de la sección 2.**
1. Los tres ejes son paralelos (perpendiculares al plano) → todos los $\hat Z_i$ salen del papel, y **todas las torsiones son 0**: $\alpha_0=\alpha_1=\alpha_2=0$.
2. La perpendicular común entre dos ejes paralelos consecutivos es el propio eslabón → $a_1=L_1$, $a_2=L_2$. $a_0=0$ porque $\{0\}$ coincide con $\{1\}$ cuando $\theta_1=0$.
3. Todo está en un plano → ningún corrimiento a lo largo de Z: $d_i=0$.
4. Herramienta: a $L_3$ del último eje, sobre $\hat X_3$.

| $i$ | $\alpha_{i-1}$ | $a_{i-1}$ | $d_i$ | $\theta_i$ |
|---|---|---|---|---|
| 1 | 0 | 0 | 0 | $\theta_1$ |
| 2 | 0 | $L_1$ | 0 | $\theta_2$ |
| 3 | 0 | $L_2$ | 0 | $\theta_3$ |
| T | 0 | $L_3$ | 0 | 0 |

**(b) Paso a paso.** Con la fórmula de la sección 6:
- $c_1=\cos30^\circ=0{,}866$, $s_1=0{,}5$; $\theta_1+\theta_2=90^\circ$ → $c_{12}=0$, $s_{12}=1$.
- $x=l_1c_1+l_2c_{12}=0{,}866+0=0{,}866$ m.
- $y=l_1s_1+l_2s_{12}=0{,}5+1=1{,}5$ m.
- Orientación de la punta: $\phi=\theta_1+\theta_2=90^\circ$ (el segundo eslabón apunta derecho hacia arriba).

Chequeo con dibujo: el codo está en $(0{,}866;\,0{,}5)$ (primer eslabón a 30°) y desde ahí el segundo eslabón sube 1 m vertical → $(0{,}866;\,1{,}5)$. ✔

**(c) RP.** Eje 1 perpendicular al plano; eje 2 (prismática) **en** el plano, a lo largo del brazo.
| $i$ | $\alpha_{i-1}$ | $a_{i-1}$ | $d_i$ | $\theta_i$ |
|---|---|---|---|---|
| 1 | 0 | 0 | 0 | $\theta_1$ |
| 2 | $\pm90^\circ$ | 0 | $d_2$ (variable) | 0 |
- Fila 2: el eje de la prismática corta al eje 1 ($a_1=0$) y es perpendicular a él ($\alpha_1=\pm90^\circ$, según el sentido elegido para $\hat Z_2$).
- Ahora la variable es $d_2$ y el ángulo $\theta_2$ queda **fijo** (0): en una prismática se intercambian los papeles de $d$ y $\theta$.
- Directa: la punta está a distancia $d_2$ en la dirección del brazo: $(d_2c_1,\;d_2s_1)$.


> [!example]- Preguntas de examen típicas
> 1. Armar la tabla DH de un robot dado (PUMA 560, RRR planar, un robot con una prismática).
> 2. Calcular ${}^{0}_{n}T$ y la posición de la punta.
> 3. Diferencia DH estándar vs. modificada.
> 4. ¿Por qué la asignación DH no es única?
> Ejercicios recomendados en el cronograma: Craig cap. 3: 3, 4, 8, 13.
