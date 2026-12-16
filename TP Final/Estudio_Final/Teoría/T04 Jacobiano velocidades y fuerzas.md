---
tags: [automacion, teoria, primer-parcial]
fuente: "Clase 05 Jacobianos · Craig cap. 5 · Resumen 04"
---
# T04 · Jacobiano: velocidades, singularidades y fuerzas estáticas

> [!abstract] En una línea
> El **Jacobiano** $J(\Theta)$ es la matriz que traduce **velocidades articulares → velocidad de la herramienta**: $\nu=J\dot\Theta$. Su traspuesta hace el camino inverso con fuerzas: **fuerza en la herramienta → torques en los motores**: $\tau=J^T\mathcal F$. Donde $J$ pierde rango, el robot está en una **singularidad**.

← [[T03 Cinemática inversa]] · ↑ [[00 Índice Automación Industrial|Índice]] · → [[T05 Dinámica]]

> [!info] Antes de leer
> [[T02 Cinemática directa y DH]] y [[T03 Cinemática inversa]]. Producto vectorial, derivadas y valores singulares están en los recuadros **Repaso** de esta nota.

---

## 1. Velocidad lineal y angular
### Velocidad angular

> [!note]+ Repaso: producto vectorial, velocidad angular y torque
> **Producto vectorial** $a\times b$: vector perpendicular a los dos, con la regla de la mano derecha (ver el repaso de [[T01 Descripciones espaciales#2. Posición: un vector|T01 §2]], donde está también su forma de matriz $(a\times)$).
>
> **Velocidad angular** $\omega$: vector a lo largo del eje de giro; su módulo dice qué tan rápido gira (rad/s). Un punto a distancia $r$ del eje se mueve con $v=\omega\times r$.
>
> **Torque o momento**: la "fuerza de giro". Una fuerza $F$ aplicada a distancia $r$ produce $N=r\times F$.

Si una terna gira, su velocidad angular $\Omega$ es un vector: **dirección** = eje de giro, **módulo** = qué tan rápido.

De dónde sale (derivación algebraica): como $RR^T=I$, derivando $\dot RR^T+R\dot R^T=0$ → la matriz $S=\dot RR^T$ es **antisimétrica** ($S=-S^T$). Una antisimétrica 3×3 tiene solo 3 números, y son las componentes de $\Omega$:
$$
\dot R R^T = S = \begin{bmatrix}0&-\Omega_z&\Omega_y\\\Omega_z&0&-\Omega_x\\-\Omega_y&\Omega_x&0\end{bmatrix},\qquad S\,P=\Omega\times P
$$
(Es la misma $S$ de la fórmula de Cayley en [[T01 Descripciones espaciales#6.5 Cayley y cuaterniones (mención)|T01]].)

### Velocidad de un punto de un cuerpo que gira y se traslada

![[r04_fig01.png|500]]
*La terna {B} se traslada con velocidad ᴬV_BORG respecto de {A}; el punto Q está fijo en {B} (Craig fig. 5.3).*

$$
{}^{A}V_Q={}^{A}V_{B\,ORG}+{}^{A}_{B}R\,{}^{B}V_Q+{}^{A}\Omega_B\times{}^{A}_{B}R\,{}^{B}Q
$$
En palabras: velocidad del origen de B + lo que se mueve el punto dentro de B + lo que lo arrastra el giro ($\omega\times r$).

> [!tip] Con la mano en la masa
> Una calesita: un chico parado en el borde, a radio $r$, gira con $\omega$. Su velocidad es $\omega\times r$: perpendicular al radio, de módulo $\omega r$. Si además camina hacia afuera, se le suma esa velocidad relativa.

---

## 2. Propagación eslabón a eslabón (de la base a la punta)
Cada eslabón tiene la velocidad del anterior **más** lo que agrega su propia articulación.

Notación: ${}^{i}P_{i+1}$ es el origen de $\{i+1\}$ visto desde $\{i\}$ (lo que en T01 escribíamos ${}^{i}P_{i+1\,ORG}$); sale de la última columna de ${}^{i}_{i+1}T$. ${}^{i+1}\hat Z_{i+1}=(0,0,1)$: el eje propio, visto desde su propia terna.

**Articulación rotacional $i+1$:**
$$
{}^{i+1}\omega_{i+1}={}^{i+1}_{\;\;i}R\,{}^{i}\omega_i+\dot\theta_{i+1}\,{}^{i+1}\hat Z_{i+1}
$$
$$
{}^{i+1}v_{i+1}={}^{i+1}_{\;\;i}R\left({}^{i}v_i+{}^{i}\omega_i\times{}^{i}P_{i+1}\right)
$$
**Articulación prismática $i+1$:**
$$
{}^{i+1}\omega_{i+1}={}^{i+1}_{\;\;i}R\,{}^{i}\omega_i,\qquad
{}^{i+1}v_{i+1}={}^{i+1}_{\;\;i}R\left({}^{i}v_i+{}^{i}\omega_i\times{}^{i}P_{i+1}\right)+\dot d_{i+1}\,{}^{i+1}\hat Z_{i+1}
$$

> [!tip] En palabras
> - **ω**: el giro del eslabón anterior (traído a mi terna con $R$) **+** mi propio giro sobre mi eje Z.
> - **v**: la velocidad del origen anterior **+** lo que me arrastra el giro anterior a lo largo del brazo que nos separa ($\omega\times P$). Si soy prismática, sumo además mi deslizamiento.
> - Una rotacional **no** agrega velocidad lineal en su propio origen (gira en el lugar).

Arranco con la base quieta (${}^0\omega_0={}^0v_0=0$) y voy hasta la punta. Al final, si quiero todo en la base: ${}^{0}v_N={}^{0}_{N}R\,{}^{N}v_N$.

---

## 3. El Jacobiano

> [!note]+ Repaso: derivadas
> - **Punto arriba** = derivada respecto del tiempo: $\dot\theta=d\theta/dt$ es la velocidad y $\ddot\theta$ la aceleración.
> - **Regla de la cadena**: si el ángulo cambia con el tiempo, $\frac{d}{dt}\cos\theta=-\sin\theta\,\dot\theta$.
> - **Derivada parcial** $\partial f/\partial x$: cuánto cambia $f$ si muevo solo $x$ y dejo quietas las demás variables.
> - **Jacobiano en general**: si $y=f(x)$ tiene varias entradas y varias salidas, $J_{ij}=\partial y_i/\partial x_j$. Para cambios chicos, $\Delta y\approx J\,\Delta x$: es "la derivada" de una función de varias variables. En robótica, $f$ es la cinemática directa.

### Definición
$$
{}^{0}\nu=\begin{bmatrix}{}^{0}v\\{}^{0}\omega\end{bmatrix}={}^{0}J(\Theta)\,\dot\Theta
$$
- Es $6\times n$ (3 filas de velocidad lineal + 3 de angular). En un planar de posición es $2\times2$.
- **Depende de la configuración** $\Theta$: es la derivada de la cinemática directa, y la directa es no lineal.
- **Columna $j$** = la velocidad que tendría la punta si **solo** se moviera la articulación $j$ a velocidad 1.

### Dos formas de calcularlo
1. **Derivando la directa**: $J_{ij}=\partial x_i/\partial\theta_j$ (cómodo en robots planares).
2. **Propagando velocidades** (sección 2) y leyendo los coeficientes de cada $\dot\theta_j$.

### Cambio de terna del Jacobiano
$$
{}^{A}J=\begin{bmatrix}{}^{A}_{B}R&0\\0&{}^{A}_{B}R\end{bmatrix}{}^{B}J
$$
(se rota por bloques: velocidad lineal y angular son vectores libres, ver [[T01 Descripciones espaciales#Puntos vs. vectores libres]]).

### Ejemplo: RR planar, muy despacio

![[r04_fig02.png|320]]
*Brazo RR: velocidades articulares θ̇₁, θ̇₂ y velocidad resultante V₃ de la punta (Craig fig. 5.8).*

Directa: $x=l_1c_1+l_2c_{12}$, $y=l_1s_1+l_2s_{12}$. Derivo respecto del tiempo (regla de la cadena, $\frac{d}{dt}c_{12}=-s_{12}(\dot\theta_1+\dot\theta_2)$):
$$
\begin{bmatrix}\dot x\\\dot y\end{bmatrix}=
\underbrace{\begin{bmatrix}-l_1s_1-l_2s_{12} & -l_2s_{12}\\ l_1c_1+l_2c_{12} & l_2c_{12}\end{bmatrix}}_{{}^{0}J}
\begin{bmatrix}\dot\theta_1\\\dot\theta_2\end{bmatrix}
$$
- **Columna 2** (mueve solo el codo): $l_2(-s_{12},c_{12})$ = perpendicular al eslabón 2, módulo $l_2$. Tiene sentido: la punta gira alrededor del codo.
- **Columna 1** (mueve solo el hombro): mirando la directa, es $(-y,\;x)$, con $(x,y)$ la posición de la punta. Ese vector es perpendicular a $(x,y)$ (su producto escalar es $-yx+xy=0$) y tiene el mismo largo $\sqrt{x^2+y^2}$: el hombro hace girar la diagonal entera como un rígido, $v=\omega\times r$.

Es el `jacobiano_RR.m` del [[TP Control explicado#2. El modelo del robot RR|TP Control]].

### Inversa: de velocidad cartesiana a articular
Si $J$ es cuadrada e invertible: $\dot\Theta=J^{-1}\nu$. Se usa para seguir trayectorias cartesianas.

---

## 4. Singularidades

> [!note]+ Repaso: rango y valores singulares
> - **Rango** de una matriz: cuántas direcciones independientes "sobreviven" al aplicarla (cuántas columnas linealmente independientes tiene). Si $\det J=0$, el rango baja y se pierde una dirección.
> - **Valores singulares** $\sigma_i$: cuánto estira la matriz en cada una de sus direcciones principales. El más chico, $\sigma_{min}$, dice cuán cerca está de aplastar alguna dirección; si vale 0, la matriz es singular.


![[r04_fig03.png|420]]
*RR con el brazo estirado (θ₂ = 0): det J = l₁l₂ sin θ₂ = 0. La punta solo puede moverse perpendicular al brazo.*

$$
\det J(\Theta)=0
$$
(Esto vale cuando $J$ es cuadrada. Si no lo es, por ejemplo $6\times n$ con $n<6$, la condición es que $J$ **pierda rango**: que sus columnas dejen de ser independientes.)

Para el RR: $\det J=l_1l_2\,s_2$ → singular en $\theta_2=0$ (brazo **estirado**) y $\theta_2=180^\circ$ (brazo **plegado**).

> [!tip] Intuición física
> Con el brazo estirado, las dos columnas de $J$ son **paralelas** (ambas perpendiculares a la misma recta). Las dos articulaciones solo pueden mover la punta **en la misma dirección**: se perdió un grado de libertad en el espacio cartesiano. No hay forma de mover la punta "hacia afuera".

Dos tipos:
- **En el borde del espacio de trabajo**: brazo estirado o plegado al máximo.
- **Interiores**: dos ejes se alinean (p. ej. ejes 4 y 6 de la muñeca colineales).

**Qué pasa cerca de una singularidad**: $\dot\Theta=J^{-1}\nu$ "explota" → para mantener una velocidad cartesiana razonable, alguna articulación tendría que ir a velocidad enorme. Los motores saturan. Por eso las trayectorias cartesianas evitan pasar cerca ([[T06 Trayectorias#7.3 Problemas geométricos de las trayectorias cartesianas]]).

**Cómo se mide "qué tan cerca"**: con el **mínimo valor singular** de $J$ ($\sigma_{min}$: cuánto estira $J$ en su dirección "más débil", ver el repaso de arriba). Si $\sigma_{min}\to0$, me acerco a una singularidad. Es lo que imprime `parte2_trayectorias.m` del [[TP Final explicado|TP Final]] (`min(svd(jacob0(q)))`).

---

## 5. Fuerzas estáticas (de la punta a la base)

![[r04_fig04.png|500]]
*Cada eslabón recibe del siguiente una fuerza f y un momento n, y se los pasa al anterior (de la punta hacia la base).*

Ahora el robot está **quieto** y empuja algo con su punta. ¿Qué torque tiene que hacer cada motor?

**Qué es cada cosa:** ${}^{i}f_i$ y ${}^{i}n_i$ son la fuerza y el momento que **el eslabón $i-1$ le hace al eslabón $i$** a través de la articulación $i$, expresados en $\{i\}$. Por acción y reacción, el eslabón $i$ le hace $-f_{i+1}$, $-n_{i+1}$ al siguiente.

**Condición inicial:** se arranca en la punta con ${}^{n+1}f_{n+1}$ y ${}^{n+1}n_{n+1}$ = la fuerza y el momento que **la herramienta le hace al entorno** (por ejemplo, empujar una pared con $F$). Si no toca nada, se arranca con cero.

Balance de fuerzas y momentos en cada eslabón quieto (lo que entra = lo que sale), **de la punta hacia la base**:
$$
{}^{i}f_i={}^{i}_{\;i+1}R\;{}^{i+1}f_{i+1}
$$
$$
{}^{i}n_i={}^{i}_{\;i+1}R\;{}^{i+1}n_{i+1}+{}^{i}P_{i+1}\times{}^{i}f_i
$$
$$
\tau_i={}^{i}n_i^{T}\,{}^{i}\hat Z_i\quad(\text{rotacional}),\qquad \tau_i={}^{i}f_i^{T}\,{}^{i}\hat Z_i\quad(\text{prismática})
$$
En palabras: la fuerza pasa igual (rotada); el momento es el que viene más el que genera esa fuerza por el brazo de palanca. El motor solo "siente" la componente **sobre su eje**; el resto lo aguanta la estructura (rodamientos).

---

## 6. La dualidad tau igual a J traspuesta por F

![[r04_fig05.png|320]]
*Una fuerza F aplicada en la punta y los torques τ₁, τ₂ que tienen que hacer los motores para equilibrarla (Craig fig. 5.12).*

$$
\boxed{\;\tau = J^{T}(\Theta)\,\mathcal F\;}
$$
$\mathcal F=(F;\,N)$ es el vector de 6 componentes con la **fuerza y el momento que la punta le hace al entorno** (en un planar de posición, solo las 2 componentes de fuerza). $J$ y $\mathcal F$ tienen que estar expresados **en la misma terna**. En el resto de la materia, cuando solo importa la fuerza, se escribe $F$.
**Por qué (trabajo virtual):** la potencia que entra por los motores es igual a la que sale por la punta (estático, sin pérdidas):
$$
\tau^T\dot\Theta=\mathcal F^T\nu=\mathcal F^TJ\dot\Theta\quad\forall\dot\Theta\;\Rightarrow\;\tau=J^T\mathcal F
$$
> [!tip] Por qué es tan elegante
> No hace falta propagar fuerzas eslabón a eslabón: **la misma matriz** que uso para velocidades, traspuesta, me da los torques. Velocidades van de las articulaciones a la punta con $J$; fuerzas van de la punta a las articulaciones con $J^T$.

En una singularidad: hay direcciones de fuerza en la punta que **no requieren torque** (las aguanta la estructura: brazo estirado empujando a lo largo de sí mismo). Es el dual de "hay direcciones en las que no me puedo mover".

**Uso en control**: para aplicar una fuerza $F$ con la punta, mando $\tau=J^TF$. Es la base del **control cartesiano con Jacobiano traspuesto** ([[T08 Control no lineal y cartesiano#5. Control cartesiano]]) y del [[TP Control explicado|TP Control]] (última línea de la ley: $\tau=J^TF$).

---

## 7. Transformar velocidades y fuerzas entre ternas

![[r04_fig06.png|500]]
*Muñeca {W}, sensor de fuerza y herramienta {T}: la lectura del sensor se traslada a la punta con estas fórmulas.*

Se llama **torsor** al vector de 6 componentes que junta velocidad lineal y angular, $(v;\,\omega)$, o fuerza y momento, $(F;\,N)$. Para un cuerpo rígido, pasar un torsor de una terna $\{B\}$ a otra $\{A\}$ pegada al mismo cuerpo ($P\times$ es la matriz antisimétrica del producto vectorial del repaso de T01):
$$
\begin{bmatrix}{}^{A}v_A\\{}^{A}\omega_A\end{bmatrix}=
\begin{bmatrix}{}^{A}_{B}R & -{}^{A}_{B}R\,{}^{B}P_{A\,ORG}\times\\0&{}^{A}_{B}R\end{bmatrix}
\begin{bmatrix}{}^{B}v_B\\{}^{B}\omega_B\end{bmatrix}
$$
**De dónde sale:** las dos ternas están pegadas al **mismo cuerpo rígido**, así que giran con la misma $\omega$ (solo hay que rotarla con $R$: fila de abajo). Pero la velocidad lineal **no es la misma en todos los puntos** de un cuerpo que gira: dos puntos separados por un vector $r$ difieren en $\omega\times r$ (la calesita de la sección 1). Ese término es el bloque de arriba a la derecha; aparece con signo menos y como "$P\times$" porque $\omega\times r=-r\times\omega$.

Para fuerzas pasa lo mismo al revés: la **fuerza** es la misma en cualquier punto (solo se rota), pero el **momento** cambia al moverme, porque la fuerza ahora tiene un brazo de palanca $r$ y suma $r\times F$ (bloque de abajo a la izquierda). Por eso la matriz de fuerzas es la traspuesta de la de velocidades, igual que $J$ y $J^T$:
$$
\begin{bmatrix}{}^{A}F_A\\{}^{A}N_A\end{bmatrix}=
\begin{bmatrix}{}^{A}_{B}R & 0\\{}^{A}P_{B\,ORG}\times{}^{A}_{B}R&{}^{A}_{B}R\end{bmatrix}
\begin{bmatrix}{}^{B}F_B\\{}^{B}N_B\end{bmatrix}
$$
Sirve, por ejemplo, para pasar la lectura de un sensor de fuerza de la muñeca a la punta de la herramienta.

---

## 8. Mapa mental
```mermaid
flowchart LR
  qd[θ̇ articulares] -- J --> v[ν velocidad de la punta]
  F[𝓕 fuerza en la punta] -- Jᵀ --> tau[τ torques]
  v -. "J⁻¹ (si no es singular)" .-> qd
```

## 9. Ejercicio resuelto
**Enunciado.** RR con $l_1=l_2=1$ m en $\theta_1=30^\circ$, $\theta_2=60^\circ$ (la punta está en $(0{,}866;\,1{,}5)$, ver T02). (a) Calcular $J$ y su determinante. (b) ¿Qué velocidad tiene la punta si solo gira el hombro a 1 rad/s? (c) ¿Qué velocidades articulares hacen falta para que la punta suba a 1 m/s? (d) ¿Qué torques hacen falta para empujar hacia arriba con 10 N? (e) Obtener el mismo $J$ por propagación de velocidades.

**(a)** Con $s_1=0{,}5$, $c_1=0{,}866$, $s_{12}=1$, $c_{12}=0$:
$$
J=\begin{bmatrix}-l_1s_1-l_2s_{12}&-l_2s_{12}\\l_1c_1+l_2c_{12}&l_2c_{12}\end{bmatrix}=\begin{bmatrix}-1{,}5&-1\\0{,}866&0\end{bmatrix},\qquad\det J=(-1{,}5)(0)-(-1)(0{,}866)=0{,}866
$$
Chequeo: $\det J=l_1l_2s_2=\sin60^\circ=0{,}866$. ✔ No es singular.

**(b)** $\dot\Theta=(1,0)$: $v=J\dot\Theta=$ primera columna $=(-1{,}5;\;0{,}866)$ m/s. Es perpendicular a la diagonal base→punta (producto escalar con $(0{,}866;1{,}5)$ da $-1{,}3+1{,}3=0$ ✔) y de módulo $\sqrt3$ = largo de la diagonal ✔: el hombro hace girar todo el brazo como un rígido.

**(c)** Quiero $v=(0;\,1)$. Inversa de una 2×2: $J^{-1}=\frac{1}{\det J}\begin{bmatrix}0&1\\-0{,}866&-1{,}5\end{bmatrix}$.
$$
\dot\Theta=J^{-1}v=\frac{1}{0{,}866}\begin{bmatrix}1\\-1{,}5\end{bmatrix}=\begin{bmatrix}1{,}155\\-1{,}732\end{bmatrix}\text{ rad/s}
$$
**(d)** $F=(0;\,10)$ N:
$$
\tau=J^TF=\begin{bmatrix}-1{,}5&0{,}866\\-1&0\end{bmatrix}\begin{bmatrix}0\\10\end{bmatrix}=\begin{bmatrix}8{,}66\\0\end{bmatrix}\text{ N·m}
$$
Interpretación física: el segundo eslabón apunta derecho hacia arriba, así que la fuerza vertical pasa **justo por el codo**: no hace momento ahí ($\tau_2=0$). El hombro siente la fuerza con brazo de palanca $x=0{,}866$ m: $10\cdot0{,}866=8{,}66$ N·m. ✔

**(e) El mismo $J$ por propagación** (sección 2), para comparar los dos métodos:
- Eslabón 1: ${}^{1}\omega_1=(0,0,\dot\theta_1)$, ${}^{1}v_1=0$ (el hombro gira en el lugar).
- Eslabón 2: ${}^{2}\omega_2=(0,0,\dot\theta_1+\dot\theta_2)$; ${}^{2}v_2={}^{2}_{1}R\,({}^{1}\omega_1\times l_1\hat X)={}^{2}_{1}R\,(0,\,l_1\dot\theta_1,\,0)=(l_1s_2\dot\theta_1,\;l_1c_2\dot\theta_1,\;0)$.
- Punta (terna $\{3\}$, a $l_2$ sobre $\hat X_2$, sin articulación propia): ${}^{3}v_3={}^{2}v_2+{}^{2}\omega_2\times l_2\hat X=(l_1s_2\dot\theta_1,\;l_1c_2\dot\theta_1+l_2(\dot\theta_1+\dot\theta_2),\;0)$.
- Pasar a la base: ${}^{0}v={}^{0}_{3}R\,{}^{3}v_3$ con ${}^{0}_{3}R=R_Z(\theta_1+\theta_2)$. Haciendo la cuenta y agrupando por $\dot\theta_1$ y $\dot\theta_2$ se obtiene exactamente la matriz de la sección 3 (por ejemplo, la componente $x$ es $c_{12}l_1s_2\dot\theta_1-s_{12}(l_1c_2\dot\theta_1+l_2\dot\theta_1+l_2\dot\theta_2)=(-l_1s_1-l_2s_{12})\dot\theta_1-l_2s_{12}\dot\theta_2$, usando $s_{12}c_2-c_{12}s_2=s_1$). ✔

> [!example]- Preguntas de examen típicas
> 1. Calcular $J$ de un robot planar (derivando y propagando) y verificar que dan igual.
> 2. Encontrar las singularidades y explicarlas físicamente.
> 3. Demostrar $\tau=J^T\mathcal F$ por trabajo virtual.
> 4. Torques para que la punta haga una fuerza dada.
> 5. Expresar $J$ en otra terna.
> Ejercicios recomendados en el cronograma: Craig cap. 5: 3, 7, 12, 13, 18, 19.
