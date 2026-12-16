---
tags: [automacion, teoria, segundo-parcial]
fuente: "Clase 10 · Craig cap. 10 · Marco teórico 2do parcial, Parte III"
---
# T08 · Control no lineal de manipuladores
*Basado en la clase 10 (Control no lineal de manipuladores) y en Craig, Introduction to Robotics, cap. 10.*

← [[T07 Control lineal]] · ↑ [[00 Índice Automación Industrial|Índice]] · → [[T09 Control de fuerza e híbrido]]

---

## 1. De lineal a no lineal — la idea de "cancelar" la no linealidad

En [[T07 Control lineal|T07]] supusimos que cada articulación es independiente y que su inercia es constante. En realidad el robot es **no lineal** (aparecen $\sin\theta$, $\dot\theta^2$, productos $\dot\theta_i\dot\theta_j$…) y **acoplado** (mover una articulación genera torques en las otras). Con ganancias fijas el amortiguamiento no es uniforme en el espacio de trabajo.

**¿Por qué no linealizar?** Linealizar alrededor de un punto de operación sirve si el sistema se queda cerca de ese punto. Un manipulador se mueve por todo su espacio de trabajo: ninguna linealización vale en todos lados. Si quisiéramos ganancias fijas, los polos "se moverían" con la posición.

La solución es la misma estructura particionada del cap. 9 ([[T07 Control lineal#4. Particionamiento de la ley de control|T07 §4]]), pero ahora la parte basada en el modelo contiene el **modelo no lineal**: calcula exactamente el término que hay que restar para que, visto desde $f'$, el sistema vuelva a ser una masa unitaria. Se llama **ley de control linealizante**: usa un término no lineal para "cancelar" la no linealidad de la planta, y el lazo cerrado queda lineal.

> [!note] Notación
> A la entrada del servo (la "aceleración pedida") Craig la llama $f'$ en un sistema masa–resorte, $\tau'$ en un robot articular y $\ddot X^*$ en cartesiano. Es siempre lo mismo: lo que el servo le pide a la masa unitaria.

### 1.1 Ejemplo 1 DOF no lineal — resorte cúbico (Craig ej. 10.1)

Un resorte no lineal $f=qx^3$ en lugar de $f=kx$:
$$
m\ddot x+b\dot x+qx^3=f\tag{10.1}
$$

![[m06_fig16.png|650]]
*Figura 1: (Craig figs. 10.1 y 10.2) Izquierda: característica fuerza–desplazamiento del resorte cúbico. Derecha: sistema de control no lineal. Recuadro amarillo: servo; recuadro azul: parte basada en el modelo.*

Particionamos $f=\alpha f'+\beta$ con
$$
\alpha=m,\qquad \beta=b\dot x+qx^3,\qquad f'=\ddot x_d+k_v\dot e+k_pe\tag{10.2, 10.3}
$$
El servo $f'$ es el mismo **PD + feedforward** de [[T07 Control lineal#5. Control de seguimiento de trayectorias|T07 §5]]; lo único nuevo está en $\beta$. Reemplazando: $m\ddot x+b\dot x+qx^3=mf'+b\dot x+qx^3\;\Rightarrow\;\ddot x=f'\;\Rightarrow\;\ddot e+k_v\dot e+k_pe=0$. Los polos del lazo cerrado quedan **fijos**, independientemente de la posición, aunque la rigidez del resorte real cambie con $x$.

> [!tip] Los dos recuadros del diagrama
> El recuadro azul (**modelo**) mira el estado medido $x,\dot x$ y calcula "cuánta fuerza se come la planta" ($b\dot x+qx^3$) para devolvérsela; además escala por $m$. El recuadro amarillo (**servo**) no sabe nada de la planta: sólo ve una masa unitaria y la controla con $\ddot x_d$, $k_v$, $k_p$. Esta separación hace que el diseño de ganancias sea siempre el mismo.

### 1.2 Otro ejemplo no lineal — péndulo / manipulador de un eslabón (Craig ej. 10.3)

![[m06_p27.png|300]]
*Figura 2: (Craig fig. 10.4) Péndulo invertido o manipulador de un eslabón.*

Masa puntual $m$ en la punta de un eslabón de largo $l$ (momento de inercia $ml^2$), con rozamiento viscoso ($v\dot\theta$), de Coulomb ($c\,\operatorname{sgn}(\dot\theta)$) y gravedad:
$$
\tau=ml^2\ddot\theta+v\dot\theta+c\,\operatorname{sgn}(\dot\theta)+mlg\cos\theta\tag{10.6}
$$
Ley particionada:
$$
\alpha=ml^2,\qquad \beta=v\dot\theta+c\,\operatorname{sgn}(\dot\theta)+mlg\cos\theta\tag{10.7}
$$
$$
\tau=\alpha\tau'+\beta,\qquad \tau'=\ddot\theta_d+k_v\dot e+k_pe\tag{10.8}
$$
Otra vez, $\tau'$ es el **PD + feedforward** de siempre. El rozamiento de Coulomb ($f=c\,\operatorname{sgn}(\dot x)$, Craig ej. 10.2) es, de hecho, un modelo más realista del rozamiento en los rodamientos de las articulaciones que el viscoso; se cancela igual, incluyéndolo en $\beta$.

> [!important] Receta general del control no lineal (Craig §10.2)
> 1. Calcular una ley de control no lineal basada en el modelo que **cancele** las no linealidades del sistema.
> 2. Reducir así el sistema a uno lineal (masa unitaria) que se controla con el servo lineal simple.
>
> En cierto sentido, la ley linealizante implementa un **modelo inverso** de la planta. Obviamente, para cancelar hay que conocer la estructura y los parámetros de la no linealidad: esa es la dificultad práctica.

---

## 2. Sistemas MIMO y el problema del manipulador

### 2.1 Particionamiento matricial

Para $n$ grados de libertad la estructura es la misma pero matricial:
$$
F=\alpha F'+\beta,\qquad F'=\ddot X_d+K_v\dot E+K_pE\tag{10.9, 10.10}
$$
$F'$ es un **PD + feedforward** con una ganancia por coordenada; $\alpha$ es una matriz $n\times n$ (no necesariamente diagonal: se elige para desacoplar las ecuaciones) y $K_p$, $K_v$ matrices **diagonales** de ganancias. Desde $F'$, el sistema parece $n$ masas unitarias independientes: por eso a la parte del modelo se la llama ley **linealizante y desacoplante**.

### 2.2 Torque computado

La dinámica del manipulador ([[T05 Dinámica|T05]]), agregando un modelo de rozamiento $F(\Theta,\dot\Theta)$:
$$
\tau=M(\Theta)\ddot\Theta+V(\Theta,\dot\Theta)+G(\Theta)+F(\Theta,\dot\Theta)\tag{10.12}
$$

> [!important] Ley de control de torque computado
> $$\tau=\alpha\tau'+\beta,\qquad \alpha=M(\Theta),\qquad \beta=V(\Theta,\dot\Theta)+G(\Theta)+F(\Theta,\dot\Theta)\tag{10.13, 10.14}$$
> $$\tau'=\ddot\Theta_d+K_v\dot E+K_pE,\qquad E=\Theta_d-\Theta\tag{10.15, 10.16}$$
> El servo $\tau'$ es el mismo **PD + feedforward** de [[T07 Control lineal#5. Control de seguimiento de trayectorias|T07 §5]], ahora con una ganancia por articulación.

**Verificación.** Igualando la ley con la dinámica:
$$
M\ddot\Theta+V+G+F=M\left(\ddot\Theta_d+K_v\dot E+K_pE\right)+V+G+F\;\Rightarrow\;M\left(\ddot\Theta_d-\ddot\Theta+K_v\dot E+K_pE\right)=0.
$$
Como $M(\Theta)$ es definida positiva (invertible), queda
$$
\ddot E+K_v\dot E+K_pE=0\quad\Longleftrightarrow\quad \ddot e_i+k_{vi}\dot e_i+k_{pi}e_i=0,\quad i=1,\dots,n\tag{10.17, 10.18}
$$
La ecuación vectorial está **desacoplada** (porque $K_p$, $K_v$ son diagonales): cada articulación tiene su propia ecuación de error de segundo orden, con **polos fijos en todo el espacio de trabajo**. Se elige $k_{vi}=2\sqrt{k_{pi}}$ para amortiguamiento crítico.

> [!tip] En palabras: qué hace cada parte
> El servo decide qué **aceleración** quiere en cada articulación ($\tau'$), pero los motores entienden **torques**. La ley los traduce en dos pasos.
>
> **$M(\Theta)\,\tau'$: de aceleración a torque.** En un eslabón solo, torque = inercia × aceleración. En el robot hay dos complicaciones:
> 1. **La inercia depende de la pose.** Girar el brazo desde el hombro con el brazo estirado cuesta más que con el codo doblado: la misma aceleración pide más torque. $M(\Theta)$ sabe cuánto "pesa" el robot visto desde cada motor en la pose actual.
> 2. **Las articulaciones se empujan entre sí (acoplamiento).** Si acelerás sólo el codo, el hombro siente un tirón. Por eso $M$ es una matriz: los términos fuera de la diagonal le dan a cada motor el torque extra para que lo que hacen los otros no lo arrastre.
>
> **$V+G+F$: lo que se gasta antes de acelerar nada.** Aunque no quisieras acelerar, los motores igual tienen que hacer fuerza: $G$ para sostener el peso del brazo, $V$ por Coriolis y centrífuga (si el brazo gira, la punta "quiere salir para afuera", como en una calesita) y $F$ por el rozamiento. Si no se compensan, se "comen" parte del torque. $\beta=V+G+F$ los paga de antemano.
>
> **Resultado:** cada articulación se comporta como una masa de 1 kg independiente, y el error cumple $\ddot E+K_v\dot E+K_pE=0$ en cualquier pose. Es el mismo $\alpha$, $\beta$ de [[T07 Control lineal#4. Particionamiento de la ley de control|T07 §4]], con $\alpha=M(\Theta)$ y $\beta=V+G+F$.

![[m06_fig17.png|650]]
*Figura 3: (Craig fig. 10.5) Esquema del lazo cerrado para el robot: sistema de control basado en el modelo. Las líneas punteadas indican que $M$ y $V+G+F$ se evalúan con el estado medido.*

Las razones por las que este desempeño ideal no se logra en la práctica son dos: (1) la implementación es **digital** (tiempo de cómputo y muestreo finitos) y (2) el **modelo no es exacto**. Las vemos a continuación.

---

## 3. Consideraciones prácticas

### 3.1 Detalle de implementación — forma en espacio de configuración

El término de velocidad se puede escribir como $V(\Theta,\dot\Theta)=B(\Theta)[\dot\Theta\dot\Theta]+C(\Theta)[\dot\Theta^2]$, donde $[\dot\Theta\dot\Theta]$ es el vector de productos $\dot\theta_i\dot\theta_j$ (Coriolis) y $[\dot\Theta^2]$ el de cuadrados $\dot\theta_i^2$ (centrífugos). En esta **forma de espacio de configuración**, $M(\Theta)$, $B(\Theta)$, $C(\Theta)$ y $G(\Theta)$ dependen **sólo de la posición**.

![[m06_fig18.png|500]]
*Figura 4: (Craig fig. 10.7, diapositiva "Detalle") Implementación del torque computado con $M(\Theta)$, $B(\Theta)$, $C(\Theta)$, $G(\Theta)$ en forma de espacio de configuración y una perturbación $\tau_d$ entrando al brazo.*

- Esto mejora la parte computacional de la implementación: como dependen sólo de la posición (que cambia lentamente comparada con el período de muestreo), esas matrices se pueden recalcular en un proceso de fondo o en otra computadora a una frecuencia más baja (por ejemplo, 60 Hz) mientras el servo corre rápido (por ejemplo, 250 Hz). Es la implementación de **doble frecuencia**.
- Una alternativa es el **feedforward no lineal** (Craig fig. 10.6): calcular el modelo con la trayectoria **deseada**, $\tau_{ff}=M(\Theta_d)\ddot\Theta_d+V(\Theta_d,\dot\Theta_d)+G(\Theta_d)$, fuera del lazo (incluso off-line) y sumarle un PD rápido. Es barato, pero el desacoplamiento no es completo: la ecuación del error queda (aproximadamente, si $\Theta\approx\Theta_d$)
$$
\ddot E+M^{-1}(\Theta)K_v\dot E+M^{-1}(\Theta)K_pE=0,
$$
con ganancias efectivas que cambian con la configuración (quedan "divididas por la inercia").

**¿Qué pasa con la perturbación $\tau_d$?** Si una perturbación de torque $\tau_d$ entra en las articulaciones (con modelo perfecto):
$$
M\ddot\Theta+V+G+F=M\tau'+V+G+F+\tau_d\;\Rightarrow\;\ddot E+K_v\dot E+K_pE=M^{-1}(\Theta)\,\tau_d\tag{10.20}
$$
El lado izquierdo está desacoplado, pero el derecho no: como $M$ en general no es diagonal, una perturbación en una articulación produce errores en **todas**. Para perturbación constante, en estado estacionario ($\ddot E=\dot E=0$):
$$
E=K_p^{-1}M^{-1}(\Theta)\,\tau_d\tag{10.21}
$$
(Es la versión matricial de $e=f_{dist}/(m\,k_p)$ de [[T07 Control lineal#6. Rechazo de perturbaciones|T07 §6]].)

### 3.2 Incerteza en el modelo

Hasta ahora supusimos conocimiento ideal del modelo:
$$
\hat M(\Theta)=M(\Theta),\qquad \hat V(\Theta,\dot\Theta)=V(\Theta,\dot\Theta),\qquad \hat G(\Theta)=G(\Theta),\qquad \hat F(\Theta,\dot\Theta)=F(\Theta,\dot\Theta)\tag{10.22}
$$
donde el **sombrero** indica nuestro modelo (lo que el controlador cree). Si la igualdad no se cumple, la planta sigue siendo $\tau=M\ddot\Theta+V+G+F$ pero la ley usa los modelos:
$$
\tau=\alpha\tau'+\beta,\qquad \alpha=\hat M(\Theta),\qquad \beta=\hat V(\Theta,\dot\Theta)+\hat G(\Theta)+\hat F(\Theta,\dot\Theta)\tag{10.24}
$$
**Derivación.** Igualando: $M\ddot\Theta+V+G+F=\hat M(\ddot\Theta_d+K_v\dot E+K_pE)+\hat V+\hat G+\hat F$. Sumamos y restamos $\hat M\ddot\Theta$ del lado izquierdo:
$$
\begin{aligned}
&\hat M\ddot\Theta+(M-\hat M)\ddot\Theta+V+G+F=\hat M\ddot\Theta_d+\hat MK_v\dot E+\hat MK_pE+\hat V+\hat G+\hat F\\
&\Rightarrow\;\hat M\left(\ddot E+K_v\dot E+K_pE\right)=(M-\hat M)\ddot\Theta+(V-\hat V)+(G-\hat G)+(F-\hat F)
\end{aligned}
$$
(usando $\ddot E=\ddot\Theta_d-\ddot\Theta$).

> [!important] Ecuación del error con incerteza de modelo
> $$\ddot E+K_v\dot E+K_pE=\hat M^{-1}\left[(M-\hat M)\ddot\Theta+(V-\hat V)+(G-\hat G)+(F-\hat F)\right]\tag{10.25}$$
> Si el modelo es exacto, el lado derecho es cero. Si no, el desajuste actúa como una **perturbación** que excita errores (pudiendo incluso inestabilizar el sistema). Cuanto mejor el modelo, menor el error.
>
> Es exactamente lo que se midió con `perturb(0.8)` en el [[TP Control explicado#8. Qué pasa con el modelo perturbado|TP Control]] y con "masas ×1,2" en el [[TP Final explicado#4.2 Control par calculado vs PD + gravedad|TP Final]].

### 3.3 ¿Cómo son los controles en la práctica?

Por la incerteza del modelo en aplicaciones industriales, y teniendo en cuenta que los actuadores y sensores son de muy buena prestación y con reducciones importantes (inercia efectiva casi constante, [[T07 Control lineal#7.2 Ecuaciones con la reducción inercia efectiva|T07 §7.2]]), en la práctica industrial se toma:
$$
\alpha=I,\qquad \beta=0\qquad\Rightarrow\qquad \tau=\tau'=\ddot\Theta_d+K_v\dot E+K_pE+K_i\!\int\!E\,dt\tag{10.26, 10.27}
$$
Es decir, un **PID independiente por articulación** (el PD de T07 más la integral), sin modelo (muchas veces sin siquiera $\ddot\Theta_d$). Como no hay desacoplamiento, se eligen ganancias "promedio" que dan amortiguamiento aproximadamente crítico en el centro del espacio de trabajo; en configuraciones extremas el sistema queda sub o sobreamortiguado. Por eso se usan ganancias lo más altas posible.

**Adición del término de gravedad.** La gravedad produce errores estáticos de posición (el PD "cuelga"), así que muchos fabricantes agregan sólo el modelo de gravedad, $\beta=\hat G(\Theta)$:
$$
\tau=\ddot\Theta_d+K_v\dot E+K_pE+K_i\!\int\!E\,dt+\hat G(\Theta)\tag{10.28}
$$
Es el controlador basado en modelo más simple. Ya no se puede implementar articulación por articulación (la gravedad de cada una depende de todas las posiciones). Es una de las dos leyes comparadas en el [[TP Final explicado#4.2 Control par calculado vs PD + gravedad|TP Final]].

---

## 4. Análisis de estabilidad de Lyapunov aplicado

Cuando el desacoplamiento y la linealización son exactos, el lazo es lineal y basta analizar polos. Pero cuando no lo son (PID industrial, modelo inexacto), el lazo sigue siendo no lineal: necesitamos otra herramienta. El **método directo de Lyapunov** (fundamentos en [[T10 Estabilidad Lyapunov y LaSalle|T10]]) permite concluir estabilidad **sin resolver la ecuación diferencial**, buscando una función tipo "energía" que nunca crezca. Para no confundir con el $V$ de Coriolis, a la función de Lyapunov la llamamos $\mathcal V$.

> [!tip] La idea con energía
> Para $m\ddot x+b\dot x+kx=0$, la energía total $\mathcal V=\tfrac12m\dot x^2+\tfrac12kx^2\ge0$ cumple
> $$\dot{\mathcal V}=m\dot x\ddot x+kx\dot x=\dot x(-b\dot x-kx)+kx\dot x=-b\dot x^2\le0.$$
> La energía siempre sale del sistema (salvo cuando $\dot x=0$), así que el bloque termina en reposo; y el único reposo posible es $kx=0\Rightarrow x=0$. Probamos estabilidad sin resolver nada. **Ojo:** Lyapunov dice *si* es estable, no *cómo* es la respuesta transitoria (sobreamortiguada, lenta…).

### 4.1 Ejemplo 10.5 (Krasovski–LaSalle) — resorte y amortiguador no lineales

$$
\ddot x+b(\dot x)+k(x)=0,\qquad \dot x\,b(\dot x)>0\ \text{para}\ \dot x\neq0,\qquad x\,k(x)>0\ \text{para}\ x\neq0\tag{10.39, 10.40}
$$
Las condiciones dicen que el amortiguador siempre se opone a la velocidad y el resorte siempre empuja hacia el origen (funciones de primer y tercer cuadrante). Proponemos la "energía":
$$
\mathcal V(x,\dot x)=\tfrac12\dot x^2+\int_0^xk(\lambda)\,d\lambda\tag{10.41}
$$
$$
\dot{\mathcal V}(x,\dot x)=\dot x\ddot x+k(x)\dot x=-\dot x\,b(\dot x)-k(x)\dot x+k(x)\dot x=-\dot x\,b(\dot x)\le0\tag{10.42}
$$
Aquí $\dot{\mathcal V}$ es no positiva pero sólo **semidefinida**: depende de $\dot x$ y no de $x$ (es cero en todo el eje $\dot x=0$, no sólo en el origen). Para concluir estabilidad asintótica hay que asegurarse de que el sistema no pueda "atorarse" con $x\neq0$. Estudiamos las trayectorias con $\dot x\equiv0$: entonces $\ddot x=0$ y la ecuación queda
$$
\ddot x=-k(x)\;\Rightarrow\;0=-k(x)\;\Rightarrow\;x=0\tag{10.43}
$$
como única solución. Por ende, el sistema queda inactivo sólo si $x=\dot x=\ddot x=0$. (Esto es exactamente el principio de Krasovski–LaSalle de [[T10 Estabilidad Lyapunov y LaSalle#7. Principio de invariancia de Krasovski–LaSalle|T10 §5]].)

### 4.2 Ejemplo 10.6 (Krasovski–LaSalle) — por qué funcionan los robots industriales

Robot $M(\Theta)\ddot\Theta+V(\Theta,\dot\Theta)+G(\Theta)=\tau$ con un PD más compensación de gravedad de **regulación** (ir a un punto fijo, $\Theta_d$ constante, de modo que $\dot E=-\dot\Theta$). $K_p$ y $K_d$ son diagonales con elementos positivos:
$$
\tau=K_pE-K_d\dot\Theta+G(\Theta)\tag{10.45}
$$
Lazo cerrado (se cancela $G$):
$$
M(\Theta)\ddot\Theta+V(\Theta,\dot\Theta)+K_d\dot\Theta+K_p\Theta=K_p\Theta_d\tag{10.46}
$$
Candidata de Lyapunov (energía cinética + energía de un "resorte virtual" $K_p$ estirado $E$):
$$
\mathcal V=\tfrac12\dot\Theta^TM(\Theta)\dot\Theta+\tfrac12E^TK_pE\ge0\tag{10.47}
$$
(siempre $\ge0$ porque $M$ y $K_p$ son definidas positivas, y es 0 sólo si $\dot\Theta=0$ y $E=0$). Derivando, con $\dot E=-\dot\Theta$:
$$
\begin{aligned}
\dot{\mathcal V}&=\tfrac12\dot\Theta^T\dot M(\Theta)\dot\Theta+\dot\Theta^TM(\Theta)\ddot\Theta-E^TK_p\dot\Theta\\
&=\tfrac12\dot\Theta^T\dot M(\Theta)\dot\Theta-\dot\Theta^TK_d\dot\Theta-\dot\Theta^TV(\Theta,\dot\Theta) &&\text{(usando } M\ddot\Theta=K_pE-K_d\dot\Theta-V\text{)}\\
&=-\dot\Theta^TK_d\dot\Theta\le0
\end{aligned}\tag{10.48}
$$
En el segundo paso, $\dot\Theta^TK_pE$ y $E^TK_p\dot\Theta$ son el mismo número ($K_p$ es simétrica) y se cancelan. En el último paso usamos la identidad (Craig ejercicio 6.17)
$$
\tfrac12\dot\Theta^T\dot M(\Theta)\dot\Theta=\dot\Theta^TV(\Theta,\dot\Theta)\tag{10.49}
$$
que sale de la estructura de las ecuaciones de Lagrange (físicamente: **las fuerzas de Coriolis/centrífugas no hacen trabajo neto**; ver [[T05 Dinámica#Coriolis y centrífugas no hacen trabajo (propiedad usada en control)|T05]]).

$\dot{\mathcal V}$ es semidefinida negativa (vale cero si $\dot\Theta=0$ aunque $E\neq0$). ¿Puede atorarse con error? Si $\dot\Theta\equiv0$ entonces $\ddot\Theta=0$ y (10.46) da $K_p\Theta=K_p\Theta_d\Rightarrow K_pE=0$; como $K_p$ es no singular, $E=0$ (10.50, 10.51). **Conclusión: estabilidad asintótica global.**

> [!important] Por qué importa
> Esta prueba explica, en buena medida, por qué funcionan los robots industriales actuales: casi todos usan un servo simple por error, a veces con modelo de gravedad, muy parecido a (10.45). **No hace falta el modelo completo para llegar al punto; el modelo completo hace falta para seguir trayectorias con desempeño uniforme.**

---

## 5. Control cartesiano

Hasta ahora la trayectoria deseada venía en espacio articular. Pero muchas veces queremos que el efector siga rectas u otras curvas definidas en coordenadas cartesianas ([[T06 Trayectorias#7. Trayectorias en espacio cartesiano|T06 §7]]).

### 5.1 Feedback en joint, feedforward cartesiano

Se convierte la trayectoria cartesiana a articular (fuera del lazo) y luego se usa un control articular:
$$
\Theta_d=\mathrm{INVKIN}(\chi_d),\qquad \dot\Theta_d=J^{-1}(\Theta)\dot\chi_d,\qquad \ddot\Theta_d=\dot J^{-1}(\Theta)\dot\chi_d+J^{-1}(\Theta)\ddot\chi_d\tag{10.52}
$$
(En la diapositiva, CININV = cinemática inversa, y $\dot J^{-1}$ significa la derivada temporal de $J^{-1}$, es decir $\tfrac{d}{dt}(J^{-1})$.) Es computacionalmente caro hacerlo analíticamente; en la práctica sólo se calcula $\Theta_d$ y se obtienen velocidades y aceleraciones por diferencias numéricas, lo que amplifica ruido e introduce retardo.

### 5.2 Feedback cartesiano

La posición medida se transforma con la cinemática directa $\mathrm{Cin}(\Theta)$ (en los diagramas "Kin") a coordenadas cartesianas y se compara con la deseada: el error se forma en espacio cartesiano, $\delta X=X_d-X$. La conversión de coordenadas queda dentro del lazo (más cálculo por ciclo, menor frecuencia de muestreo posible).

![[m06_fig19.png|650]]
*Figura 5: (Craig figs. 10.10 y 10.11) Arriba: esquema articular con entrada de camino cartesiano. Abajo: concepto de control cartesiano.*

### 5.3 Esquemas intuitivos — Jacobiano inverso y Jacobiano traspuesto

![[m06_fig20.png|480]]
*Figura 6: (Craig figs. 10.12 y 10.13) Arriba: controlador con Jacobiano inverso. Abajo: con Jacobiano traspuesto (por claridad no se muestra la realimentación de velocidad).*

- **Jacobiano inverso**: si el error cartesiano $\delta X$ es chico, se mapea a un error articular $\delta\Theta=J^{-1}\delta X$ (porque $\delta X\approx J\,\delta\Theta$), que se multiplica por ganancias para obtener torques: $\tau=K_p\,\delta\Theta+K_v\,\delta\dot\Theta$, un **PD articular** sobre ese error.
- **Jacobiano traspuesto**: el error cartesiano se multiplica por ganancias para dar una fuerza cartesiana $F=K\,\delta X$ (piénsela como un **resorte** que tira del efector hacia el punto deseado), (con la realimentación de velocidad, un **PD cartesiano**), y se convierte en torques con la relación estática $\tau=J^TF$ (dualidad velocidad/fuerza, [[T04 Jacobiano velocidades y fuerzas#6. La dualidad tau igual a J traspuesta por F|T04 §6]]).

Ambos se llegaron por intuición: funcionan (se pueden estabilizar con ganancias adecuadas y realimentación de velocidad), pero no bien: no se pueden elegir ganancias fijas que den polos fijos de lazo cerrado; la respuesta **varía con la configuración** del brazo. (Notar que $J^{-1}\neq J^T$ salvo en un manipulador estrictamente cartesiano.)

### 5.4 Desacoplamiento cartesiano (Jacobiano traspuesto con modelo)

Para tener dinámica de error constante en todo el espacio, hacemos lo mismo que en el caso articular pero con la dinámica escrita en coordenadas cartesianas ([[T05 Dinámica#8. Dinámica en espacio cartesiano|T05 §8]]):
$$
F=M_x(\Theta)\ddot\chi+V_x(\Theta,\dot\Theta)+G_x(\Theta)\tag{10.53}
$$
donde $F$ es una fuerza–momento ficticia aplicada en el efector, $M_x$ la matriz de masa cartesiana, $V_x$ los términos de velocidad y $G_x$ los de gravedad, todos expresados en el espacio cartesiano. Se obtienen de la dinámica articular con el Jacobiano. Como $\dot\chi=J\dot\Theta$, derivando $\ddot\chi=\dot J\dot\Theta+J\ddot\Theta$, o sea $\ddot\Theta=J^{-1}(\ddot\chi-\dot J\dot\Theta)$. Reemplazando en $\tau=M\ddot\Theta+V+G$ y usando $F=J^{-T}\tau$:
$$
M_x=J^{-T}MJ^{-1},\qquad V_x=J^{-T}\left(V-MJ^{-1}\dot J\dot\Theta\right),\qquad G_x=J^{-T}G.
$$
Como no podemos aplicar una fuerza directamente en el efector, la convertimos en torques articulares:

> [!important] Desacoplamiento cartesiano
> $$F=M_x(\Theta)\left(\ddot\chi_d+K_v\dot E+K_pE\right)+V_x(\Theta,\dot\Theta)+G_x(\Theta),\qquad \tau=J^T(\Theta)\,F\tag{10.54}$$
> El paréntesis es el **PD + feedforward** de siempre, ahora sobre el error cartesiano $E=\chi_d-\chi$: el **feedforward** es $\ddot\chi_d$, la aceleración cartesiana deseada que sale de la trayectoria (se conoce de antemano, no depende de ninguna medición); $K_v\dot E+K_pE$ es el PD que corrige con lo medido. $V_x$ y $G_x$ no son feedforward: son la compensación del modelo ($\beta$), calculada con el estado **medido**. Resultado: $\ddot E+K_v\dot E+K_pE=0$ **en coordenadas cartesianas**, críticamente amortiguado en todas las configuraciones, y sin necesidad de convertir la trayectoria: los caminos cartesianos se describen directamente. **Es la base del [[TP Control explicado|TP Control]].**

> [!tip] Cómo leerla, término a término
> - El paréntesis es la **aceleración cartesiana que quiero** para la punta: la de la trayectoria más la corrección del servo (igual que $\tau'$, pero en $x,y,z$).
> - $M_x$ la convierte en la **fuerza** necesaria para darle esa aceleración a la "masa" que se siente en la punta.
> - $V_x+G_x$ agrega lo que se "come" la dinámica (Coriolis, centrífugas, peso) vista desde la punta.
> - $\tau=J^TF$ pasa esa fuerza a torques de los motores.

![[m06_fig21.png|700]]
*Figura 7: Control feedback cartesiano con $J^T$ y modelo dinámico cartesiano. (a) Esquema basado en el modelo cartesiano (Craig fig. 10.14). (b) En espacio de configuración: $V_x=B_x(\Theta)[\dot\Theta\dot\Theta]+C_x(\Theta)[\dot\Theta^2]$ (Craig fig. 10.15).*

En la implementación práctica (b), igual que en el caso articular, $M_x$, $B_x$, $C_x$, $G_x$ y $J$ dependen sólo de la posición y se actualizan a menor frecuencia (por ejemplo, ≤ 100 Hz) mientras el servo corre rápido (por ejemplo, 500 Hz).

> [!note] Control adaptativo (mención)
> Si los parámetros del modelo no se conocen bien, los errores de servo de (10.25) se pueden usar para ajustar los parámetros del modelo hasta que los errores desaparezcan: el sistema "aprende" su propia dinámica (Craig fig. 10.16).

---

## 6. Ejercicio resuelto

> [!example] Enunciado
> Péndulo de un eslabón (Craig ej. 10.3) con $m=2$ kg, $l=0{,}5$ m, $v=0{,}1$ N·m·s, $c=0{,}2$ N·m, $g=9{,}81$ m/s². Se quiere error críticamente amortiguado con $\omega_n=10$ rad/s. (a) Escribir la ley de torque computado. (b) ¿Qué torque manda el controlador cuando el eslabón está horizontal ($\theta=0$), quieto, sin error y con $\ddot\theta_d=2$ rad/s²? (c) Si el modelo cree que la masa es 1,6 kg (20 % menos), ¿qué error estacionario queda con el eslabón quieto en $\theta=0$?
>
> 1. **Ganancias**: $k_p=\omega_n^2=100$, $k_v=2\sqrt{100}=20$.
> 2. **Modelo**: $\alpha=ml^2=2\cdot0{,}25=0{,}5$ kg·m²; $\beta=0{,}1\dot\theta+0{,}2\operatorname{sgn}(\dot\theta)+2\cdot0{,}5\cdot9{,}81\cos\theta=0{,}1\dot\theta+0{,}2\operatorname{sgn}(\dot\theta)+9{,}81\cos\theta$.
> 3. **Ley (a)**: $\tau=0{,}5\left(\ddot\theta_d+20\dot e+100e\right)+0{,}1\dot\theta+0{,}2\operatorname{sgn}(\dot\theta)+9{,}81\cos\theta$.
> 4. **(b)** Con $e=\dot e=0$, $\dot\theta=0$, $\theta=0$: $\tau=0{,}5\cdot2+9{,}81=10{,}81$ N·m (1 N·m para acelerar, 9,81 N·m para sostener el peso).
> 5. **(c)** Quieto, $\ddot\theta=\dot\theta=0$: la planta necesita $\tau=mlg=9{,}81$ N·m. El controlador con $\hat m=1{,}6$ entrega $\hat\alpha\cdot100e+\hat mlg=0{,}4\cdot100e+7{,}85$. Igualando: $40e=9{,}81-7{,}85=1{,}96\Rightarrow e=0{,}049$ rad ≈ 2,8°. Es el término $(G-\hat G)$ de (10.25), que actúa como perturbación constante: $e=\hat\alpha^{-1}(G-\hat G)/k_p=1{,}96/(0{,}4\cdot100)$.

> [!example]- Preguntas de examen típicas
> 1. Ley de torque computado y demostración de que el error queda desacoplado.
> 2. Ecuación del error con modelo inexacto: interpretar.
> 3. Prueba de Lyapunov del PD + gravedad (Craig 10.6).
> 4. Jacobiano inverso vs. traspuesto vs. desacoplamiento cartesiano.
