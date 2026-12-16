---
tags: [automacion, teoria, primer-parcial]
fuente: "Clases 06 Dinámica · Craig cap. 6 · Resúmenes 05"
---
# T05 · Dinámica: Newton–Euler y Euler–Lagrange

> [!abstract] En una línea
> La dinámica responde: **¿qué torques tienen que hacer los motores para que el robot se mueva como quiero?** El resultado de todo el capítulo es una sola ecuación:
> $$\tau=M(\Theta)\ddot\Theta+V(\Theta,\dot\Theta)+G(\Theta)$$
> (inercia × aceleración + efectos de velocidad + gravedad). Hay dos caminos para obtenerla: **Newton–Euler** (fuerzas, eslabón a eslabón) y **Lagrange** (energías).

← [[T04 Jacobiano velocidades y fuerzas]] · ↑ [[00 Índice Automación Industrial|Índice]] · → [[T06 Trayectorias]]

> [!info] Antes de leer
> [[T04 Jacobiano velocidades y fuerzas]]. La mecánica básica (Newton, inercia, energía) está en el **Repaso** de la sección 2.

---

## 0. Para qué la queremos
- **Dinámica inversa** (dado $\Theta,\dot\Theta,\ddot\Theta$ → $\tau$): es lo que usa el **control** ([[T08 Control no lineal y cartesiano#2.2 Torque computado]]). En el toolbox: `rne()`.
- **Dinámica directa** (dado $\tau$ → $\ddot\Theta$, y se integra): es lo que usa la **simulación**. En el toolbox: `accel()`.

---

## 1. Ingredientes de cinemática (aceleraciones)
### Derivada de un vector en una terna que gira

![[r05_fig01.png|360]]
*Un vector ᴮP fijo en {B}; como {B} gira con velocidad Ω respecto de {A}, visto desde {A} el vector cambia.*

Si un vector ${}^{B}P$ está fijo en una terna $\{B\}$ que gira con velocidad angular ${}^{A}\Omega_B$, visto desde $\{A\}$ su punta se mueve como un punto de una calesita: $\frac{d}{dt}\left({}^{A}P\right)={}^{A}\Omega_B\times{}^{A}P$. Por eso al derivar aparecen siempre términos "$\omega\times$".

### Aceleración de un punto de un cuerpo rígido

![[r05_fig02.png|500]]
*La terna {B} se traslada y además gira respecto de {A}; el punto Q se describe desde {B}.*

Punto $Q$ de un cuerpo con terna $\{B\}$ que se traslada y gira respecto de $\{A\}$; todo escrito en $\{A\}$, con ${}^{A}Q={}^{A}_{B}R\,{}^{B}Q$ el vector desde el origen de $\{B\}$ hasta el punto, $\dot v_{ORG}$ la aceleración de ese origen, y $\omega$, $\dot\omega$ la velocidad y aceleración angular de $\{B\}$:
$$
{}^{A}\dot v_Q={}^{A}\dot v_{B\,ORG}+\dot\omega\times{}^{A}Q+\omega\times(\omega\times{}^{A}Q)\;(+\;2\,\omega\times v_{rel}+a_{rel}\text{ si el punto se mueve dentro del cuerpo})
$$
- $\dot\omega\times Q$: aceleración **tangencial** (por acelerar el giro).
- $\omega\times(\omega\times Q)$: **centrípeta** (apunta al eje).
- $2\omega\times v_{rel}$: **Coriolis** (aparece con prismáticas o productos de velocidades).

### Aceleración angular propagada (rotacional)
$$
{}^{i+1}\dot\omega_{i+1}={}^{i+1}_{\;\;i}R\,{}^{i}\dot\omega_i+{}^{i+1}_{\;\;i}R\,{}^{i}\omega_i\times\dot\theta_{i+1}{}^{i+1}\hat Z_{i+1}+\ddot\theta_{i+1}{}^{i+1}\hat Z_{i+1}
$$
El término del medio aparece porque el eje propio **está siendo arrastrado** por el giro del anterior.

---

## 2. Magnitudes de masa

> [!note]+ Repaso: mecánica básica
> - **Newton**: $F=ma$, donde $a$ es la aceleración del **centro de masa** del cuerpo.
> - **Momento de inercia** $I$: la "masa" para girar. Depende de cómo está repartida la masa respecto del eje ($I=\sum mr^2$): una barra cuesta más girarla desde una punta que desde el centro. El equivalente de Newton para giros es $\tau=I\dot\omega$.
> - **Energía cinética** $\tfrac12mv^2+\tfrac12I\omega^2$; **energía potencial gravitatoria** $mgh$.
> - **Potencia** = fuerza × velocidad = torque × velocidad angular.
> - Cuando algo gira aparecen fuerzas "ficticias": **centrífuga** (empuja hacia afuera del eje, crece con $\omega^2$) y **Coriolis** (aparece si además te movés respecto de lo que gira: si caminás hacia el borde de una calesita, sentís un empujón de costado, en contra del giro).

- **Masa** $m$ y **centro de masa** $P_C$.
- **Tensor de inercia** ${}^{C}I$ (3×3, simétrico): describe cómo se reparte la masa respecto del centro de masa. Diagonal = momentos de inercia ($\int(y^2+z^2)dm$…); fuera de la diagonal = productos de inercia ($-\int xy\,dm$…).
- **Steiner** (ejes paralelos): ${}^{A}I={}^{C}I+m\left[P_C^TP_C\,I_3-P_CP_C^T\right]$.
- En los TPs: masas **puntuales** en la punta de cada eslabón → tensor de inercia nulo respecto del CM (TP Control). En el TP Final las inercias salen del **URDF** oficial del Dobot.

## 3. Newton y Euler para un sólido

![[r05_fig03.png|520]]
*Newton: la fuerza F produce la aceleración del centro de masa.*


![[r05_fig04.png|600]]
*Euler: el momento N produce la aceleración angular de un cuerpo que gira con ω.*

$$
F=m\,\dot v_C\qquad(\text{Newton: traslación del centro de masa})
$$
$$
N={}^{C}I\,\dot\omega+\omega\times{}^{C}I\,\omega\qquad(\text{Euler: rotación})
$$
El término $\omega\times I\omega$ es **giroscópico**: aparece aunque $\dot\omega=0$ si el cuerpo gira alrededor de un eje que no es principal.

---

## 4. Newton–Euler iterativo (el algoritmo)
> [!important] La idea
> **Ida (de la base a la punta)**: calculo velocidades y aceleraciones de cada eslabón → con eso, la fuerza $F_i$ y el momento $N_i$ que **necesita** cada eslabón para moverse así.
> **Vuelta (de la punta a la base)**: cada eslabón tiene que recibir de su anterior lo que necesita él **más** lo que le pasa al siguiente → el torque de cada motor es la parte de ese momento sobre su eje.

```mermaid
flowchart LR
  subgraph IDA[Pasada saliente: base → punta]
    direction LR
    a1[ω, ω̇, v̇ eslabón 1] --> a2[eslabón 2] --> a3[… eslabón n]
  end
  subgraph VUELTA[Pasada entrante: punta → base]
    direction RL
    b3[f, n eslabón n] --> b2[eslabón 2] --> b1[eslabón 1]
  end
  a3 --> b3
```

Notación: ${}^{i+1}\hat Z_{i+1}=(0,0,1)$ es el eje de la articulación visto desde su terna; ${}^{i+1}P_{C_{i+1}}$ es el centro de masa del eslabón $i+1$ visto desde su terna; ${}^{i}P_{i+1}$ es el origen de $\{i+1\}$ visto desde $\{i\}$.

### Pasada saliente ($i=0\to n-1$), articulación rotacional
$$
\begin{aligned}
{}^{i+1}\omega_{i+1}&={}^{i+1}_{\;\;i}R\,{}^{i}\omega_i+\dot\theta_{i+1}\,{}^{i+1}\hat Z_{i+1}\\
{}^{i+1}\dot\omega_{i+1}&={}^{i+1}_{\;\;i}R\,{}^{i}\dot\omega_i+{}^{i+1}_{\;\;i}R\,{}^{i}\omega_i\times\dot\theta_{i+1}\,{}^{i+1}\hat Z_{i+1}+\ddot\theta_{i+1}\,{}^{i+1}\hat Z_{i+1}\\
{}^{i+1}\dot v_{i+1}&={}^{i+1}_{\;\;i}R\left[{}^{i}\dot\omega_i\times{}^{i}P_{i+1}+{}^{i}\omega_i\times({}^{i}\omega_i\times{}^{i}P_{i+1})+{}^{i}\dot v_i\right]\\
{}^{i+1}\dot v_{C_{i+1}}&={}^{i+1}\dot\omega_{i+1}\times{}^{i+1}P_{C_{i+1}}+{}^{i+1}\omega_{i+1}\times({}^{i+1}\omega_{i+1}\times{}^{i+1}P_{C_{i+1}})+{}^{i+1}\dot v_{i+1}\\
{}^{i+1}F_{i+1}&=m_{i+1}\,{}^{i+1}\dot v_{C_{i+1}}\\
{}^{i+1}N_{i+1}&={}^{C}I_{i+1}\,{}^{i+1}\dot\omega_{i+1}+{}^{i+1}\omega_{i+1}\times{}^{C}I_{i+1}\,{}^{i+1}\omega_{i+1}
\end{aligned}
$$
### Si la articulación $i+1$ es prismática
Cambian tres líneas (el eslabón no gira respecto del anterior, pero desliza $d_{i+1}$ sobre su eje):
$$
\begin{aligned}
{}^{i+1}\omega_{i+1}&={}^{i+1}_{\;\;i}R\,{}^{i}\omega_i,\qquad {}^{i+1}\dot\omega_{i+1}={}^{i+1}_{\;\;i}R\,{}^{i}\dot\omega_i\\
{}^{i+1}\dot v_{i+1}&={}^{i+1}_{\;\;i}R\left[{}^{i}\dot\omega_i\times{}^{i}P_{i+1}+{}^{i}\omega_i\times({}^{i}\omega_i\times{}^{i}P_{i+1})+{}^{i}\dot v_i\right]+2\,{}^{i+1}\omega_{i+1}\times\dot d_{i+1}\,{}^{i+1}\hat Z_{i+1}+\ddot d_{i+1}\,{}^{i+1}\hat Z_{i+1}
\end{aligned}
$$
El término $2\omega\times\dot d\hat Z$ es el **Coriolis**: deslizar dentro de algo que gira. En la vuelta, la "fuerza del motor" de una prismática es la componente de la fuerza sobre su eje: $\tau_{i}={}^{i}f_i^{T}\,{}^{i}\hat Z_i$.

### Pasada entrante ($i=n\to1$)

![[r05_fig05.png|500]]
*Fuerzas y momentos sobre el eslabón i: lo que le hace el eslabón anterior (fᵢ, nᵢ), lo que le hace el siguiente (−fᵢ₊₁, −nᵢ₊₁) y lo que necesita para acelerar (Fᵢ, Nᵢ).*

$$
\begin{aligned}
{}^{i}f_i&={}^{i}_{\;i+1}R\,{}^{i+1}f_{i+1}+{}^{i}F_i\\
{}^{i}n_i&={}^{i}N_i+{}^{i}_{\;i+1}R\,{}^{i+1}n_{i+1}+{}^{i}P_{C_i}\times{}^{i}F_i+{}^{i}P_{i+1}\times{}^{i}_{\;i+1}R\,{}^{i+1}f_{i+1}\\
\tau_i&={}^{i}n_i^{T}\,{}^{i}\hat Z_i
\end{aligned}
$$
Si la punta empuja algo, arranco la vuelta con ${}^{n+1}f_{n+1}$, ${}^{n+1}n_{n+1}$ = la fuerza y el momento que **la herramienta le hace al entorno** (misma convención que en la estática de T04); si no toca nada, con cero.

> [!tip] ¿Por qué la ida tiene que terminar antes de la vuelta?
> Porque la vuelta **usa** $F_i$ y $N_i$ de cada eslabón, y esos salen de las aceleraciones de la ida. El eslabón 1 necesita saber qué le pide el 2, que necesita saber qué le pide el 3… hasta la punta. Es una dependencia matemática, no una elección.

Comparando con la [[T04 Jacobiano velocidades y fuerzas#5. Fuerzas estáticas (de la punta a la base)|estática]]: la vuelta es la misma propagación de fuerzas, solo que ahora cada eslabón suma su propia $F_i$, $N_i$ inercial.

### La gravedad "gratis"
En vez de agregar el peso a cada eslabón, arranco con
$$
{}^{0}\dot v_0=-\vec g
$$
donde $\vec g$ es el **vector** gravedad (apunta hacia abajo, módulo $g=9{,}81$ m/s²); entonces ${}^{0}\dot v_0$ apunta **hacia arriba**. Ejemplo: si en la base la gravedad es $-g\hat Y_0$, se arranca con ${}^{0}\dot v_0=(0,\,g,\,0)$.
Es como si la base acelerara hacia arriba a 1 g: el efecto sobre los eslabones es idéntico al peso (principio de equivalencia), y se propaga solo.

---

## 5. Ejemplo RR planar con masas en las puntas

![[r05_fig08.png|320]]
*El brazo RR con masas puntuales m₁ y m₂ en las puntas (un péndulo doble).*

Masas $m_1, m_2$ concentradas en el extremo de cada eslabón ($I=0$), largos $l_1,l_2$, gravedad en $-\hat Y_0$.

### Desarrollo completo con Newton–Euler (paso a paso)
**Datos que usa el algoritmo:**
- Centros de masa en la punta de cada eslabón: ${}^{1}P_{C1}=l_1\hat X_1$, ${}^{2}P_{C2}=l_2\hat X_2$. Origen de $\{2\}$ visto desde $\{1\}$: ${}^{1}P_2=l_1\hat X_1$.
- Masas puntuales → $I=0$ → $N_1=N_2=0$.
- Rotaciones: ${}^{i}_{i+1}R=R_Z(\theta_{i+1})=\begin{bmatrix}c_{i+1}&-s_{i+1}&0\\s_{i+1}&c_{i+1}&0\\0&0&1\end{bmatrix}$ y ${}^{i+1}_{\;\;i}R$ es su traspuesta.
- Gravedad con el truco de la sección 4: ${}^{0}\dot v_0=g\hat Y_0=(0,g,0)$. La punta no toca nada: $f_3=n_3=0$.

Todos los vectores van con componentes $(x,y,z)$ en la terna del eslabón correspondiente.

**Ida, eslabón 1:**
- ${}^{1}\omega_1=(0,0,\dot\theta_1)$, $\;{}^{1}\dot\omega_1=(0,0,\ddot\theta_1)$ (la base no gira).
- ${}^{1}\dot v_1={}^{1}_{0}R\,{}^{0}\dot v_0=(gs_1,\;gc_1,\;0)$ (la gravedad vista desde el eslabón 1).
- Centro de masa: $\dot\omega\times P_C=(0,\,l_1\ddot\theta_1,\,0)$ (tangencial) y $\omega\times(\omega\times P_C)=(-l_1\dot\theta_1^2,\,0,\,0)$ (centrípeta, apunta al eje). Sumando:
$$
{}^{1}\dot v_{C1}=(-l_1\dot\theta_1^2+gs_1,\;\;l_1\ddot\theta_1+gc_1,\;\;0),\qquad {}^{1}F_1=m_1\,{}^{1}\dot v_{C1}
$$
**Ida, eslabón 2:**
- ${}^{2}\omega_2=(0,0,\dot\theta_1+\dot\theta_2)$, $\;{}^{2}\dot\omega_2=(0,0,\ddot\theta_1+\ddot\theta_2)$ (en el plano, los giros se suman y el término cruzado de la fórmula es 0 porque los dos ejes son paralelos).
- Aceleración del origen de $\{2\}$ (el codo): es la misma cuenta que el centro de masa 1 (está en el mismo punto), rotada a la terna 2 con ${}^{2}_{1}R$:
$$
{}^{2}\dot v_2=(l_1\ddot\theta_1s_2-l_1\dot\theta_1^2c_2+gs_{12},\;\;l_1\ddot\theta_1c_2+l_1\dot\theta_1^2s_2+gc_{12},\;\;0)
$$
(se usaron $c_2s_1+s_2c_1=s_{12}$ y $c_2c_1-s_2s_1=c_{12}$).
- Centro de masa 2: le sumo su tangencial $(0,\,l_2(\ddot\theta_1+\ddot\theta_2),\,0)$ y su centrípeta $(-l_2(\dot\theta_1+\dot\theta_2)^2,\,0,\,0)$:
$$
{}^{2}\dot v_{C2}=\big(l_1\ddot\theta_1s_2-l_1\dot\theta_1^2c_2+gs_{12}-l_2(\dot\theta_1+\dot\theta_2)^2,\;\;l_1\ddot\theta_1c_2+l_1\dot\theta_1^2s_2+gc_{12}+l_2(\ddot\theta_1+\ddot\theta_2),\;\;0\big)
$$
$$
{}^{2}F_2=m_2\,{}^{2}\dot v_{C2}
$$
**Vuelta, eslabón 2:** $f_2=F_2$ (no hay nada más allá). Momento: ${}^{2}n_2={}^{2}P_{C2}\times F_2=l_2\hat X\times F_2$, que solo tiene componente $z$ igual a $l_2F_{2y}$. Como $\tau_2$ es la componente $z$:
$$
\tau_2=m_2l_2\big(l_1\ddot\theta_1c_2+l_1\dot\theta_1^2s_2+gc_{12}+l_2(\ddot\theta_1+\ddot\theta_2)\big)
$$
**Vuelta, eslabón 1:** ${}^{1}n_1={}^{1}_{2}R\,{}^{2}n_2+{}^{1}P_{C1}\times F_1+{}^{1}P_2\times{}^{1}_{2}R\,f_2$. Componente $z$, término por término:
- ${}^{1}_{2}R\,{}^{2}n_2$: la rotación en Z no cambia la componente $z$ → aporta $\tau_2$.
- $l_1\hat X\times F_1$ → $l_1F_{1y}=m_1l_1(l_1\ddot\theta_1+gc_1)$.
- $l_1\hat X\times({}^{1}_{2}R\,f_2)$ → $l_1$ por la componente $y$ de $f_2$ rotada, que es $s_2F_{2x}+c_2F_{2y}$. Haciendo la cuenta (y usando $s_2s_{12}+c_2c_{12}=c_1$):
$s_2\dot v_{C2,x}+c_2\dot v_{C2,y}=l_1\ddot\theta_1+gc_1-l_2s_2(\dot\theta_1+\dot\theta_2)^2+l_2c_2(\ddot\theta_1+\ddot\theta_2)$.
$$
\tau_1=\tau_2+m_1l_1^2\ddot\theta_1+m_1l_1gc_1+m_2l_1\big(l_1\ddot\theta_1+gc_1-l_2s_2(\dot\theta_1+\dot\theta_2)^2+l_2c_2(\ddot\theta_1+\ddot\theta_2)\big)
$$
**Último paso — juntar términos.** Reemplazando $\tau_2$ y agrupando: los $\ddot\theta$ dan $m_2l_2^2(\ddot\theta_1+\ddot\theta_2)+m_2l_1l_2c_2(2\ddot\theta_1+\ddot\theta_2)+(m_1+m_2)l_1^2\ddot\theta_1$; los de velocidad, $m_2l_1l_2s_2\dot\theta_1^2-m_2l_1l_2s_2(\dot\theta_1+\dot\theta_2)^2=-m_2l_1l_2s_2\dot\theta_2^2-2m_2l_1l_2s_2\dot\theta_1\dot\theta_2$; y los de gravedad, $m_2l_2gc_{12}+(m_1+m_2)l_1gc_1$.

**Resultado:**
$$
\tau_1=m_2l_2^2(\ddot\theta_1+\ddot\theta_2)+m_2l_1l_2c_2(2\ddot\theta_1+\ddot\theta_2)+(m_1+m_2)l_1^2\ddot\theta_1
-m_2l_1l_2s_2\dot\theta_2^2-2m_2l_1l_2s_2\dot\theta_1\dot\theta_2+m_2l_2gc_{12}+(m_1+m_2)l_1gc_1
$$
$$
\tau_2=m_2l_1l_2c_2\ddot\theta_1+m_2l_1l_2s_2\dot\theta_1^2+m_2l_2gc_{12}+m_2l_2^2(\ddot\theta_1+\ddot\theta_2)
$$

**En forma matricial** ($B$ y $C$ son solo nombres para los coeficientes de los términos de Coriolis y centrífugos, se explican en la sección 6; no tienen nada que ver con la terna $\{B\}$ ni con el subíndice $C$ de centro de masa. Exactamente `dinamica_RR.m` del [[TP Control explicado#2. El modelo del robot RR|TP Control]]):
$$
M=\begin{bmatrix}(m_1+m_2)l_1^2+m_2l_2^2+2m_2l_1l_2c_2 & m_2l_2^2+m_2l_1l_2c_2\\ m_2l_2^2+m_2l_1l_2c_2 & m_2l_2^2\end{bmatrix}
$$
$$
V=\underbrace{\begin{bmatrix}-2m_2l_1l_2s_2\\0\end{bmatrix}}_{B}\dot\theta_1\dot\theta_2+\underbrace{\begin{bmatrix}0&-m_2l_1l_2s_2\\m_2l_1l_2s_2&0\end{bmatrix}}_{C}\begin{bmatrix}\dot\theta_1^2\\\dot\theta_2^2\end{bmatrix},\qquad
G=\begin{bmatrix}m_2l_2gc_{12}+(m_1+m_2)l_1gc_1\\m_2l_2gc_{12}\end{bmatrix}
$$
(En el TP Control el robot está en un plano **horizontal** → $G=0$.)

> [!tip] Chequeos de sentido común
> - $M$ es **simétrica y definida positiva** (siempre).
> - $M_{11}$ es máxima con el brazo estirado ($c_2=1$): cuesta más girar el hombro con el brazo extendido (como girar con los brazos abiertos).
> - Si $m_2=0$, todo lo del eslabón 2 desaparece.

---

## 6. Forma general de la ecuación

> [!note]+ Repaso: matriz simétrica y definida positiva
> - **Simétrica**: $A=A^T$.
> - **Definida positiva**: $x^TAx>0$ para todo $x\neq0$. Intuición: $\tfrac12x^TAx$ es como una energía que nunca es negativa. Por eso la matriz de masas cumple esto: $\tfrac12\dot\Theta^TM\dot\Theta$ es la energía cinética del robot. Una matriz definida positiva siempre es invertible.

$$
\tau=M(\Theta)\ddot\Theta+V(\Theta,\dot\Theta)+G(\Theta)\;(+\;F(\Theta,\dot\Theta)\text{ fricción})
$$
| Término | Qué es "en criollo" | Depende de |
|---|---|---|
| $M(\Theta)\ddot\Theta$ | **Inercia**: cuánto cuesta acelerar. $M$ cambia con la pose. Los términos fuera de la diagonal son el **acoplamiento**: acelerar una articulación empuja a las otras. | posición |
| $V(\Theta,\dot\Theta)$ | Fuerzas **centrífugas** ($\dot\theta_i^2$) y de **Coriolis** ($\dot\theta_i\dot\theta_j$): aparecen solo con el robot en movimiento | posición y velocidad |
| $G(\Theta)$ | **Gravedad**: lo que hace falta para sostener el brazo quieto | posición |
| $F$ | Fricción viscosa $v\dot\theta$ y de Coulomb $c\,\mathrm{sgn}(\dot\theta)$ | velocidad |

### Coriolis y centrífugas no hacen trabajo (propiedad usada en control)
Las fuerzas de $V$ solo "redistribuyen" movimiento, no agregan ni sacan energía. Se escribe:
$$
\tfrac12\dot\Theta^T\dot M\dot\Theta=\dot\Theta^TV(\Theta,\dot\Theta)
$$
**De dónde sale** (sin gravedad ni fricción): la energía cinética es $k=\tfrac12\dot\Theta^TM\dot\Theta$; derivando, $\dot k=\dot\Theta^TM\ddot\Theta+\tfrac12\dot\Theta^T\dot M\dot\Theta$. La potencia que entregan los motores es $\tau^T\dot\Theta=\dot\Theta^T(M\ddot\Theta+V)$. Como no hay pérdidas, $\dot k=\tau^T\dot\Theta$; igualando, se cancela $\dot\Theta^TM\ddot\Theta$ y queda la propiedad. Se usa en la prueba de Lyapunov de [[T08 Control no lineal y cartesiano#4.2 Ejemplo 10.6 (Krasovski–LaSalle) — por qué funcionan los robots industriales|T08 §4]].

### Forma en espacio de configuración
$$
\tau=M(\Theta)\ddot\Theta+B(\Theta)[\dot\Theta\dot\Theta]+C(\Theta)[\dot\Theta^2]+G(\Theta)
$$
con $[\dot\Theta\dot\Theta]=(\dot\theta_1\dot\theta_2,\dot\theta_1\dot\theta_3,\dots)$ y $[\dot\Theta^2]=(\dot\theta_1^2,\dots)$. **Ventaja**: $M, B, C, G$ dependen **solo de la posición** → se pueden recalcular más lento que el lazo de control ([[T08 Control no lineal y cartesiano#3. Consideraciones prácticas]]).

---

## 7. Euler–Lagrange (el camino por energías)

![[r05_fig06.png|280]]
*Péndulo simple: una sola variable q = θ y un torque τ en el pivote.*


![[r05_fig07.png|600]]
*El cero de la energía potencial se elige como se quiera (en el pivote o abajo): cambia u por una constante y las ecuaciones de movimiento no cambian.*

### Receta
1. Energía cinética de cada eslabón: $k_i=\tfrac12m_iv_{C_i}^Tv_{C_i}+\tfrac12\omega_i^T{}^{C}I_i\,\omega_i$. Total: $k=\tfrac12\dot\Theta^TM(\Theta)\dot\Theta$.
2. Energía potencial: $u_i=-m_i\,\vec g^{\,T}\,{}^{0}P_{C_i}+u_{ref}$ ($\vec g$ el vector gravedad, ${}^{0}P_{C_i}$ el centro de masa en la base; es "$mgh$" escrito con vectores).
3. Ecuación de Lagrange, para cada articulación: $\frac{d}{dt}\frac{\partial\mathcal L}{\partial\dot\theta_i}-\frac{\partial\mathcal L}{\partial\theta_i}=\tau_i$ con $\mathcal L=k-u$. Como $u$ no depende de las velocidades, se puede separar en:
$$
\frac{d}{dt}\frac{\partial k}{\partial\dot\theta_i}-\frac{\partial k}{\partial\theta_i}+\frac{\partial u}{\partial\theta_i}=\tau_i
$$

> [!example]- Ejemplo: péndulo simple
> $k=\tfrac12ml^2\dot\theta^2$, $u=mgl(1-\cos\theta)$.
> $\frac{d}{dt}(ml^2\dot\theta)-0+mgl\sin\theta=\tau\;\Rightarrow\;\tau=ml^2\ddot\theta+mgl\sin\theta$.

> [!example]- Ejemplo: manipulador RP (rotacional + prismática)
>
> ![[r05_fig09.png|460]]
> *Manipulador RP: primera articulación rotacional (θ₁), segunda prismática (d₂).*
>
> Datos (Craig ej. 6.5): el centro de masa del eslabón 1 está a $l_1$ del eje; el del eslabón 2 a distancia $d_2$ (variable); $I_{zz1}$, $I_{zz2}$ son los momentos de inercia de cada eslabón respecto de un eje paralelo a $\hat Z$ que pasa por su centro de masa. $\theta_1$ se mide desde la horizontal (por eso la gravedad aparece con $\cos\theta_1$; si se midiera desde la vertical sería $\sin\theta_1$).
> $\tau_1=(m_1l_1^2+I_{zz1}+I_{zz2}+m_2d_2^2)\ddot\theta_1+2m_2d_2\dot d_2\dot\theta_1+(m_1l_1+m_2d_2)g\cos\theta_1$
> $f_2=m_2\ddot d_2-m_2d_2\dot\theta_1^2+m_2g\sin\theta_1$
> Se ve el **Coriolis** ($2m_2d_2\dot d_2\dot\theta_1$: estirar el brazo mientras gira frena el giro, como el patinador) y la **centrífuga** ($-m_2d_2\dot\theta_1^2$: el giro tira la prismática hacia afuera).

### El RR por Lagrange (mismo resultado que con Newton–Euler)
1. **Velocidades de las masas.** Masa 1 (en el codo): $|v_1|^2=l_1^2\dot\theta_1^2$. Masa 2 (en la punta): derivando la directa $x=l_1c_1+l_2c_{12}$, $y=l_1s_1+l_2s_{12}$ y sumando cuadrados,
$|v_2|^2=l_1^2\dot\theta_1^2+l_2^2(\dot\theta_1+\dot\theta_2)^2+2l_1l_2c_2\,\dot\theta_1(\dot\theta_1+\dot\theta_2)$.
2. **Energías.** $k=\tfrac12m_1|v_1|^2+\tfrac12m_2|v_2|^2$; con la gravedad en $-\hat Y_0$, $u=m_1gl_1s_1+m_2g(l_1s_1+l_2s_{12})$.
3. **Articulación 2.**
   - $\dfrac{\partial k}{\partial\dot\theta_2}=m_2l_2^2(\dot\theta_1+\dot\theta_2)+m_2l_1l_2c_2\dot\theta_1$ → derivo en el tiempo: $m_2l_2^2(\ddot\theta_1+\ddot\theta_2)+m_2l_1l_2c_2\ddot\theta_1-m_2l_1l_2s_2\dot\theta_1\dot\theta_2$.
   - $\dfrac{\partial k}{\partial\theta_2}=-m_2l_1l_2s_2\dot\theta_1(\dot\theta_1+\dot\theta_2)$ (lo resto, así que cambia de signo).
   - $\dfrac{\partial u}{\partial\theta_2}=m_2gl_2c_{12}$.
   - Sumando: $\tau_2=m_2l_2^2(\ddot\theta_1+\ddot\theta_2)+m_2l_1l_2c_2\ddot\theta_1+m_2l_1l_2s_2\dot\theta_1^2+m_2l_2gc_{12}$. ✔ (igual que en la sección 5)
4. **Articulación 1.** $\dfrac{\partial k}{\partial\dot\theta_1}=(m_1+m_2)l_1^2\dot\theta_1+m_2l_2^2(\dot\theta_1+\dot\theta_2)+m_2l_1l_2c_2(2\dot\theta_1+\dot\theta_2)$; su derivada temporal da los términos de $\ddot\theta$ de $\tau_1$ y, por $\frac{d}{dt}c_2=-s_2\dot\theta_2$, el término $-m_2l_1l_2s_2\dot\theta_2(2\dot\theta_1+\dot\theta_2)$. $k$ no depende de $\theta_1$ ($\partial k/\partial\theta_1=0$) y $\partial u/\partial\theta_1=(m_1+m_2)gl_1c_1+m_2gl_2c_{12}$. Resultado: el mismo $\tau_1$ de la sección 5. ✔

### ¿Cuál conviene?
| Newton–Euler | Lagrange |
|---|---|
| Algoritmo **numérico** eficiente (lo que usa `rne`) | Mejor para **ecuaciones cerradas** a mano |
| Da también las fuerzas internas | Solo pide velocidades (energías), no aceleraciones |
| Hay que cuidar vectores y ternas | Hay que derivar mucho |
Los dos dan **la misma ecuación**.

---

## 8. Dinámica en espacio cartesiano
Para controlar directamente en $x,y,z$ ([[T08 Control no lineal y cartesiano#5. Control cartesiano]]) escribo la dinámica con la aceleración de la punta $\ddot\chi$ y una fuerza ficticia $\mathcal F$ en la punta:
$$
\mathcal F=M_x(\Theta)\ddot\chi+V_x(\Theta,\dot\Theta)+G_x(\Theta)
$$
**Derivación paso a paso:**
1. $\dot\chi=J\dot\Theta\;\Rightarrow\;\ddot\chi=J\ddot\Theta+\dot J\dot\Theta$, donde $\dot J$ se calcula derivando cada elemento de $J$ en el tiempo con la regla de la cadena (cada $c_1$ da $-s_1\dot\theta_1$, cada $c_{12}$ da $-s_{12}(\dot\theta_1+\dot\theta_2)$, etc.; para el RR está escrito en el [[TP Control explicado#2. El modelo del robot RR|TP Control]]). Despejando: $\ddot\Theta=J^{-1}(\ddot\chi-\dot J\dot\Theta)$.
2. Reemplazo en $\tau=M\ddot\Theta+V+G$.
3. Uso $\mathcal F=J^{-T}\tau$ (de [[T04 Jacobiano velocidades y fuerzas#6. La dualidad tau igual a J traspuesta por F|la dualidad]]) → premultiplico por $J^{-T}$.

$$
M_x=J^{-T}MJ^{-1},\qquad V_x=J^{-T}\left(V-MJ^{-1}\dot J\dot\Theta\right),\qquad G_x=J^{-T}G
$$
$M_x$ = **la masa que sentís si empujás la punta con la mano**: depende de la dirección y de la pose. Cerca de una singularidad, en la dirección "trabada", $M_x\to\infty$.

---

## 9. Fricción
($v$ y $c$ son acá coeficientes de fricción, no velocidad ni coseno.)
- **Viscosa**: $\tau=v\dot\theta$.
- **Coulomb**: $\tau=c\,\mathrm{sgn}(\dot\theta)$ (constante, cambia de signo con la velocidad). Es más realista para rodamientos.
- Combinadas: $\tau=c\,\mathrm{sgn}(\dot\theta)+v\dot\theta$.

## 10. Ejercicio resuelto
**Enunciado.** RR con $l_1=l_2=1$ m, $m_1=m_2=1$ kg, en un plano **vertical** ($g=9{,}81$ m/s²). El brazo está **quieto** en $\theta_1=30^\circ$, $\theta_2=60^\circ$. ¿Qué torques hacen falta para sostenerlo? Verificar con el Jacobiano.

**Paso 1 — qué términos quedan.** Quieto: $\dot\Theta=\ddot\Theta=0$ → se anulan $M\ddot\Theta$ y $V$. Solo queda $\tau=G(\Theta)$.

**Paso 2 — evaluar $G$.** $c_1=0{,}866$; $\theta_1+\theta_2=90^\circ$ → $c_{12}=0$:
$$
\tau_1=m_2l_2gc_{12}+(m_1+m_2)l_1gc_1=0+2\cdot9{,}81\cdot0{,}866=16{,}99\text{ N·m},\qquad\tau_2=m_2l_2gc_{12}=0
$$
**Paso 3 — interpretación.** El eslabón 2 apunta derecho hacia arriba: su peso pasa por el codo y no hace momento ahí ($\tau_2=0$). El hombro sostiene dos pesos de 9,81 N (el del codo y el de la punta), los dos a $0{,}866$ m horizontales del hombro: $2\cdot9{,}81\cdot0{,}866$. ✔

**Paso 4 — verificación con [[T04 Jacobiano velocidades y fuerzas#6. La dualidad tau igual a J traspuesta por F|$\tau=J^TF$]].** Para sostener el peso de la punta hay que empujarla hacia arriba con $F=(0;\,9{,}81)$: con el $J$ del ejercicio de T04, $J^TF=(9{,}81\cdot0{,}866;\;0)=(8{,}50;\;0)$. La masa del codo es como la punta de un brazo de 1 eslabón: $9{,}81\cdot l_1c_1=8{,}50$. Total $\tau_1=17{,}0$ N·m, $\tau_2=0$. ✔ Coinciden: la gravedad en el modelo dinámico es exactamente la estática de T04.

> [!example]- Preguntas de examen típicas
> 1. Plantear Newton–Euler para un RR o un RP (ida y vuelta) y llegar a $\tau_1,\tau_2$.
> 2. Mismo robot por Lagrange.
> 3. Identificar en la ecuación qué término es inercia, Coriolis, centrífugo y gravedad.
> 4. ¿Por qué la ida debe terminar antes de la vuelta?
> 5. Pasar la dinámica a espacio cartesiano.
> Ejercicios recomendados en el cronograma: Craig cap. 6: 8, 10, 12, 14, 16.
