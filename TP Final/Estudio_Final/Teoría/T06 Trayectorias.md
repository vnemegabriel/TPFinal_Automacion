---
tags: [automacion, teoria, segundo-parcial]
fuente: "Clase 07 · Craig cap. 7 · Marco teórico 2do parcial, Parte I"
---
# T06 · Generación de trayectorias
*Basado en la clase 07 ("Feedforward de posiciones, velocidades y aceleraciones") y en Craig, Introduction to Robotics, cap. 7.*

← [[T05 Dinámica]] · ↑ [[00 Índice Automación Industrial|Índice]] · → [[T07 Control lineal]]

> [!note] Dónde cae en la cursada
> En el cronograma 2026 trayectorias son las clases 13–14, antes del primer parcial; en las diapositivas está con el material del segundo parcial. Conviene confirmar con la cátedra en qué parcial entra.

---

## 1. Qué es una trayectoria y para qué sirve

> [!abstract] Definición
> Una **trayectoria** es el historial en el tiempo de la posición, la velocidad y la aceleración de cada grado de libertad del manipulador: $\theta_i(t)$, $\dot\theta_i(t)$, $\ddot\theta_i(t)$ para $i=1,\dots,n$.

La diferencia con un **camino** (o ruta) es el tiempo: un camino dice *por dónde* pasa el robot; una trayectoria dice además *cuándo* pasa por cada punto. Por eso, de una trayectoria se pueden derivar velocidades y aceleraciones.

![[m06_fig01.png|460]]
*Figura 1: (Craig fig. 7.1) Un manipulador se mueve desde su posición inicial hasta una posición de destino deseada de manera uniforme.*

**Cómo describimos el movimiento.** Pensamos el movimiento del manipulador como el movimiento de la terna herramienta $\{T\}$ relativa a la terna estación $\{S\}$ (ver [[T01 Descripciones espaciales|T01]]). Es la forma en que pensaría el usuario: "quiero que la pinza vaya de acá a allá", sin importarle qué hace cada articulación. Esto tiene una ventaja enorme: la descripción del movimiento queda desacoplada del robot concreto y de la herramienta concreta (si cambiamos de robot o de pinza, la tarea se describe igual).

**¿Por qué "feedforward"?** El subtítulo de la clase lo dice: el generador de trayectorias produce $\theta_d(t)$, $\dot\theta_d(t)$ y $\ddot\theta_d(t)$, que después entran *por adelantado* (feedforward) a la ley de control ([[T07 Control lineal|T07]] y [[T08 Control no lineal y cartesiano|T08]]). Si la trayectoria no es suave (por ejemplo, saltos de velocidad), la aceleración pedida sería infinita: los motores no pueden darla, el sistema se sacude y aparecen vibraciones. Por eso buscamos funciones **suaves**: continuas y con al menos primera derivada continua (idealmente también segunda).

**Dos espacios donde planificar.**
- **Espacio articular** (*joint space*): cada $\theta_i(t)$ se interpola directamente. Es barato (no hay que resolver cinemática inversa en cada instante), no tiene problemas con singularidades, pero la forma del camino del efector final en el espacio cartesiano no está controlada (en general es una curva "rara").
- **Espacio cartesiano**: se interpola la posición y orientación de $\{T\}$ y en cada instante se resuelve cinemática inversa ([[T03 Cinemática inversa|T03]]). Se controla la forma del camino (por ejemplo, una línea recta), pero es más caro y aparecen problemas geométricos (sección 7.3).

En el Dobot del [[TP Final explicado|TP Final]] son los dos comandos de movimiento: `MovJ` (espacio articular) y `MovL` (línea recta cartesiana).

En ambos casos el procedimiento es el mismo: el usuario da unos pocos puntos (inicial, final y eventualmente **puntos vía** intermedios) y nosotros elegimos una familia de funciones que pase por ellos cumpliendo restricciones de suavidad. Todo lo que sigue se escribe para **una** articulación $\theta(t)$; para $n$ articulaciones se repite lo mismo $n$ veces (cuidando que todas empiecen y terminen al mismo tiempo).

---

## 2. Polinomios cúbicos en espacio articular

### 2.1 Planteo — cuatro condiciones, cuatro incógnitas

Queremos ir de $\theta_0$ a $\theta_f$ en un tiempo $t_f$, partiendo y llegando en reposo. Eso son cuatro condiciones:
$$
\theta(0)=\theta_0,\qquad \theta(t_f)=\theta_f,\qquad \dot\theta(0)=0,\qquad \dot\theta(t_f)=0\tag{7.1, 7.2}
$$
Las dos primeras son de posición; las dos últimas piden que la velocidad sea continua (el robot estaba quieto antes y queda quieto después). Hay infinitas funciones suaves que cumplen esto (figura 2); necesitamos elegir una.

![[m06_fig02.png|420]]
*Figura 2: (Craig fig. 7.2) Varias funciones suaves posibles que interpolan entre $\theta_0$ y $\theta_f$. Todas cumplen las condiciones de borde; elegimos la más simple: un polinomio cúbico.*

**¿Por qué cúbico?** Un polinomio de grado 3 tiene exactamente 4 coeficientes, uno por condición. Con menos coeficientes no alcanza; con más, sobran grados de libertad.
$$
\theta(t)=a_0+a_1t+a_2t^2+a_3t^3\tag{7.3}
$$
$$
\dot\theta(t)=a_1+2a_2t+3a_3t^2,\qquad \ddot\theta(t)=2a_2+6a_3t\tag{7.4}
$$
Notar: la velocidad es una parábola y la aceleración una recta. El *jerk* (derivada de la aceleración, $\dddot\theta=6a_3$) es constante.

### 2.2 Derivación de los coeficientes

Imponemos las cuatro condiciones:
$$
\begin{aligned}
\theta(0)=\theta_0 &\;\Rightarrow\; \theta_0=a_0\\
\theta(t_f)=\theta_f &\;\Rightarrow\; \theta_f=a_0+a_1t_f+a_2t_f^2+a_3t_f^3\\
\dot\theta(0)=0 &\;\Rightarrow\; 0=a_1\\
\dot\theta(t_f)=0 &\;\Rightarrow\; 0=a_1+2a_2t_f+3a_3t_f^2
\end{aligned}\tag{7.5}
$$
Con $a_0=\theta_0$ y $a_1=0$ quedan dos ecuaciones lineales:
$$
a_2t_f^2+a_3t_f^3=\theta_f-\theta_0,\qquad 2a_2t_f+3a_3t_f^2=0\;\Rightarrow\;a_2=-\tfrac32a_3t_f.
$$
Reemplazando en la primera: $-\tfrac32a_3t_f^3+a_3t_f^3=\theta_f-\theta_0\;\Rightarrow\;a_3=-\dfrac{2}{t_f^3}(\theta_f-\theta_0)$, y entonces:

> [!important] Cúbica de reposo a reposo
> $$a_0=\theta_0,\qquad a_1=0,\qquad a_2=\frac{3}{t_f^2}(\theta_f-\theta_0),\qquad a_3=-\frac{2}{t_f^3}(\theta_f-\theta_0)\tag{7.6}$$
> Velocidad máxima (en $t_f/2$): $\dot\theta_{\max}=\dfrac32\,\dfrac{\theta_f-\theta_0}{t_f}$. Aceleración máxima (en los extremos): $|\ddot\theta|_{\max}=\dfrac{6|\theta_f-\theta_0|}{t_f^2}$.
>
> Con tiempo normalizado $s=t/t_f\in[0,1]$ se escribe $\theta=\theta_0+(\theta_f-\theta_0)(3s^2-2s^3)$. **Es la que usó el [[TP Control explicado#7. Caso 2.3 Control híbrido|TP Control]].**

> [!example] Ejemplo (Craig 7.1): de 15° a 75° en 3 segundos
> $\theta_0=15$, $\theta_f=75$, $t_f=3$ s. Con (7.6):
> $$a_0=15{,}0,\qquad a_1=0{,}0,\qquad a_2=\tfrac39(60)=20{,}0,\qquad a_3=-\tfrac2{27}(60)=-4{,}44$$
> $$\theta(t)=15{,}0+20{,}0t^2-4{,}44t^3,\qquad \dot\theta(t)=40{,}0t-13{,}33t^2,\qquad \ddot\theta(t)=40{,}0-26{,}66t\tag{7.7}$$
> ![[m06_ej71.png|620]]
> La posición es una "S", la velocidad una parábola con máximo 30°/s en $t=1{,}5$ s, y la aceleración baja linealmente de +40 a −40 °/s². En el robot real estas funciones se muestrean (en el libro, a 40 Hz) y cada muestra se manda al controlador.

> [!warning] Atención
> La aceleración de la cúbica **salta** en los extremos: vale 0 antes de arrancar y de golpe $+6(\theta_f-\theta_0)/t_f^2$. Es decir, la cúbica es suave en posición y velocidad, pero **no en aceleración**. Por eso más adelante aparecen la quíntica y los perfiles armónico/cicloidal.

### 2.3 Cúbicas con puntos vía

Muchas veces queremos que el robot pase por puntos intermedios (**puntos vía**) sin detenerse (por ejemplo, para esquivar un obstáculo). Entonces en cada punto vía la velocidad ya no es cero: el robot "pasa de largo". Para cada segmento entre dos puntos usamos una cúbica, pero ahora con velocidades de borde conocidas $\dot\theta_0$ y $\dot\theta_f$:
$$
\theta(0)=\theta_0,\qquad \theta(t_f)=\theta_f,\qquad \dot\theta(0)=\dot\theta_0,\qquad \dot\theta(t_f)=\dot\theta_f\tag{7.9}
$$
Imponiendo las condiciones sobre (7.3):
$$
\theta_0=a_0,\qquad \dot\theta_0=a_1,\qquad \theta_f=a_0+a_1t_f+a_2t_f^2+a_3t_f^3,\qquad \dot\theta_f=a_1+2a_2t_f+3a_3t_f^2\tag{7.10}
$$
Resolviendo igual que antes (dos ecuaciones lineales en $a_2$, $a_3$):

> [!important] Cúbica con velocidades de borde arbitrarias
> $$a_0=\theta_0,\quad a_1=\dot\theta_0,\quad a_2=\frac{3}{t_f^2}(\theta_f-\theta_0)-\frac{2}{t_f}\dot\theta_0-\frac1{t_f}\dot\theta_f,\quad a_3=-\frac{2}{t_f^3}(\theta_f-\theta_0)+\frac{1}{t_f^2}(\dot\theta_f+\dot\theta_0)\tag{7.11}$$
> Si $\dot\theta_0=\dot\theta_f=0$ se recupera (7.6). Esta fórmula se aplica segmento por segmento: la velocidad final de un segmento es la velocidad inicial del siguiente, así la velocidad queda continua en los puntos vía.

![[m06_fig03.png|460]]
*Figura 3: (Craig fig. 7.4) Puntos vía con las velocidades deseadas indicadas por las tangentes.*

**¿Quién decide la velocidad en cada punto vía?** Hay tres maneras:
1. **Especificación del usuario**: el usuario da la velocidad lineal y angular cartesiana deseada de la herramienta en cada punto vía; se convierte a velocidades articulares con el Jacobiano inverso, $\dot\Theta=J^{-1}(\Theta)\,\nu$ ([[T04 Jacobiano velocidades y fuerzas|T04]]). Problema: en una configuración singular $J$ no es invertible y no se puede imponer una velocidad cartesiana arbitraria. Además, es una carga para el usuario.
2. **Selección automática mediante heurística**: el sistema calcula las velocidades intermedias a partir de los puntos vía. Mirando la figura 3 con los puntos unidos por rectas: si la pendiente de la recta **cambia de signo** en el punto vía (el punto es un "pico" o un "valle", como $\theta_A$ o $\theta_B$), se elige velocidad cero (tiene sentido: si la articulación va a pegar la vuelta, que lo haga ahí). Si la pendiente **mantiene el signo** (como en $\theta_C$), se elige el promedio de las dos pendientes.
3. **Continuidad de la aceleración**: las velocidades en los puntos vía se eligen (resolviendo un sistema de ecuaciones) para que además la aceleración sea continua: en cada punto vía $\dot\theta^-=\dot\theta^+$ y $\ddot\theta^-=\ddot\theta^+$. El resultado es una **spline cúbica**.

> [!tip]- Cómo funciona el método 3: dos segmentos con un punto vía (no está en Craig; el método sí, Craig §7.3)
> Ir de $\theta_0$ a $\theta_g$ pasando por $\theta_v$, cada segmento dura $t_f$, con reposo al inicio y al final. Hay dos cúbicas ($a_{10}+a_{11}t+\dots$ y $a_{20}+a_{21}t+\dots$, cada una con $t$ medido desde el inicio de su segmento) ⇒ 8 incógnitas. Condiciones: posición en los extremos de cada segmento (4), velocidad nula al inicio y al final (2), y en el punto vía continuidad de velocidad (1) y de aceleración (1). Total 8: el sistema está determinado. La solución es
> $$a_{10}=\theta_0,\quad a_{11}=0,\quad a_{12}=\frac{12\theta_v-3\theta_g-9\theta_0}{4t_f^2},\quad a_{13}=\frac{-8\theta_v+3\theta_g+5\theta_0}{4t_f^3}$$
> $$a_{20}=\theta_v,\quad a_{21}=\frac{3\theta_g-3\theta_0}{4t_f},\quad a_{22}=\frac{-12\theta_v+6\theta_g+6\theta_0}{4t_f^2},\quad a_{23}=\frac{8\theta_v-5\theta_g-3\theta_0}{4t_f^3}$$
> Observar que la velocidad en el punto vía resulta $a_{21}=\dfrac{3(\theta_g-\theta_0)}{4t_f}$: no la eligió nadie, salió de pedir aceleración continua.
>
> **Caso general.** De (7.11), la aceleración al final de un tramo de duración $T$ es $-\frac{6\Delta}{T^2}+\frac{2\dot\theta_0+4\dot\theta_f}{T}$ y al principio $\frac{6\Delta}{T^2}-\frac{4\dot\theta_0+2\dot\theta_f}{T}$. Igualando el final del tramo $k$ (duración $T_k$) con el principio del $k+1$ sale, para cada punto vía interior,
> $$\frac{\dot\theta_{k-1}}{T_k}+2\left(\frac1{T_k}+\frac1{T_{k+1}}\right)\dot\theta_k+\frac{\dot\theta_{k+1}}{T_{k+1}}=3\left(\frac{\theta_k-\theta_{k-1}}{T_k^2}+\frac{\theta_{k+1}-\theta_k}{T_{k+1}^2}\right)$$
> Una ecuación por punto vía: un sistema tridiagonal con tantas incógnitas como puntos vía.

| Método | ¿Quién define las velocidades? | Ventaja | Limitación |
|---|---|---|---|
| 1. Usuario | El usuario, desde velocidad cartesiana | Control directo del movimiento | Problemas en singularidades |
| 2. Heurística | El sistema, automáticamente | Simple; sólo requiere los puntos vía | No garantiza aceleración continua |
| 3. Spline | El sistema, automáticamente | Aceleración continua | Hay que resolver un sistema de ecuaciones |

*Tabla 1: Comparación de los tres métodos para fijar las velocidades en los puntos vía. En los casos prácticos conviene ofrecer la selección automática (2) y/o la continuidad de aceleración (3).*

> [!warning] Qué pasa si las velocidades de borde no son cero (ejemplo de las diapositivas, recalculado)
> La figura muestra una cúbica de $q=0$ a $q=10$ en 8 s con $\dot q_0=-5$ y $\dot q_f=-10$. Como arranca yendo "para atrás" y tiene que llegar yendo "para atrás", la trayectoria primero retrocede, después **sobrepasa** el destino y vuelve. Moraleja: las velocidades en los puntos vía tienen que ser coherentes con la dirección del movimiento, si no aparecen sobrepasos (y posibles colisiones). Es justamente lo que evita la heurística del método 2.
> ![[m06_cubvel.png|620]]
> **Errata en la diapositiva "Perfiles más suaves aún: cúbicas":** el gráfico muestra la aceleración como un escalón (1,3 y −0,4). Eso no puede ser: en una cúbica la aceleración es lineal en $t$. Con estos datos la aceleración correcta va linealmente de ≈ +5,9 a ≈ −7,2, como en la figura.

---

## 3. Polinomios de orden superior — la quíntica

Si además queremos fijar la **aceleración** al inicio y al final (por ejemplo, $\ddot\theta=0$ para que no haya saltos de aceleración), tenemos 6 condiciones y necesitamos un polinomio de grado 5:
$$
\theta(t)=a_0+a_1t+a_2t^2+a_3t^3+a_4t^4+a_5t^5
$$
con 6 condiciones de borde (posición, velocidad y aceleración en $t=0$ y $t=t_f$). Se resuelve igual que la cúbica (sistema lineal $6\times6$). El caso que importa: **reposo a reposo con aceleraciones nulas**. Con $s=t/t_f$:
$$
\theta(t)=\theta_0+(\theta_f-\theta_0)\,(10s^3-15s^4+6s^5)
$$
Este es el polinomio que usa la función `jtraj` del Toolbox de Corke (sección 8).

> [!tip]- Quíntica con velocidades de borde dadas (Craig, caso general con aceleraciones nulas)
> Para encadenar tramos sin parar, como en la simulación de control del [[TP Final explicado#4.2 Control par calculado vs PD + gravedad|TP Final]]. Con $\Delta=\theta_f-\theta_0$:
> $$a_0=\theta_0,\quad a_1=\dot\theta_0,\quad a_2=0,\quad a_3=\frac{20\Delta-(8\dot\theta_f+12\dot\theta_0)t_f}{2t_f^3},$$
> $$a_4=\frac{-30\Delta+(14\dot\theta_f+16\dot\theta_0)t_f}{2t_f^4},\quad a_5=\frac{12\Delta-6(\dot\theta_f+\dot\theta_0)t_f}{2t_f^5}$$

---

## 4. Segmento lineal con blends parabólicos

### 4.1 Idea

Otra forma muy usada en la industria: un tramo central a **velocidad constante** (posición lineal en $t$) y, en los extremos, tramos de **aceleración constante** (posición parabólica) que "empalman" (*blend*) el reposo con la recta. Es el clásico **perfil de velocidad trapezoidal**.

![[m06_fig04.png|360]]
*Figura 4: (Craig figs. 7.6 y 7.7) Arriba: segmento lineal con blends parabólicos de duración $t_b$. Abajo: la solución no es única; todas pasan por el punto medio $(t_h,\theta_h)$.*

### 4.2 Derivación de la duración del blend $t_b$

Supongamos blends simétricos de igual duración $t_b$ y la misma aceleración $\ddot\theta$ (en módulo). Por simetría, la trayectoria pasa por el punto medio $t_h=t_f/2$, $\theta_h=(\theta_0+\theta_f)/2$. La condición de empalme es que la velocidad al final del blend sea igual a la pendiente del tramo lineal:
$$
\ddot\theta\,t_b=\frac{\theta_h-\theta_b}{t_h-t_b}\tag{7.12}
$$
donde $\theta_b$ es la posición al final del blend: $\theta_b=\theta_0+\tfrac12\ddot\theta t_b^2$ (7.13). Combinando, con $t=2t_h$:
$$
\ddot\theta\,t_b^2-\ddot\theta\,t\,t_b+(\theta_f-\theta_0)=0\tag{7.14}
$$
Es una cuadrática en $t_b$; tomando la raíz más chica (el blend dura menos que la mitad):

> [!important] Blend parabólico
> $$t_b=\frac t2-\frac{\sqrt{\ddot\theta^2t^2-4\ddot\theta(\theta_f-\theta_0)}}{2\ddot\theta},\qquad\text{con la condición}\qquad \ddot\theta\ge\frac{4(\theta_f-\theta_0)}{t^2}\tag{7.15, 7.16}$$
> Se elige libremente la aceleración (dentro de lo que dan los motores) y de ahí sale $t_b$. Si se da la igualdad en (7.16), el tramo lineal desaparece (dura cero) y la velocidad es un triángulo. Al subir $\ddot\theta$, el blend se acorta; en el límite $\ddot\theta\to\infty$ el perfil es puramente lineal (con saltos de velocidad). Si $\theta_f<\theta_0$, $\ddot\theta$ es negativa y todo vale igual con los signos.

> [!example] Distintos $t_b$ y aceleraciones dan distintos perfiles (Craig fig. 7.8)
> Mismo movimiento que antes (15° → 75° en 3 s). La aceleración mínima admisible es $4\cdot60/9=26{,}7$ °/s². (a) Con aceleración alta (40 °/s²) el blend es corto y la velocidad es un trapecio con meseta larga. (b) Con aceleración cercana a la mínima (27 °/s²) el blend ocupa casi todo el movimiento y la velocidad es casi un triángulo (pico más alto).
> ![[m06_ej78.png|520]]
> Diferentes estrategias, diferentes compromisos: más aceleración ⇒ menos velocidad pico, pero más esfuerzo de los motores y saltos de aceleración más grandes.

---

## 5. Puntos vía con blends parabólicos

Ahora generalizamos a varios puntos vía: segmentos lineales entre puntos vía consecutivos, unidos por blends parabólicos alrededor de cada punto.

![[m06_fig05.png|400]]
*Figura 5: (Craig figs. 7.9 y 7.10) Arriba: segmentos lineales con blends; $j,k,l$ son tres puntos consecutivos, $t_{djk}$ la duración especificada entre $j$ y $k$, $t_k$ la duración del blend en $k$, $t_{jk}$ la duración del tramo lineal. Abajo: pseudo puntos vía para forzar el paso por el punto original.*

**Puntos interiores.** Dadas las posiciones $\theta_k$, las duraciones deseadas $t_{djk}$ y el módulo de la aceleración en cada blend $|\ddot\theta_k|$:
$$
\begin{aligned}
\dot\theta_{jk}&=\frac{\theta_k-\theta_j}{t_{djk}} &&\text{(velocidad del tramo lineal)}\\
\ddot\theta_k&=\operatorname{sgn}(\dot\theta_{kl}-\dot\theta_{jk})\,|\ddot\theta_k| &&\text{(signo: hacia dónde cambia la velocidad)}\\
t_k&=\frac{\dot\theta_{kl}-\dot\theta_{jk}}{\ddot\theta_k} &&\text{(tiempo para cambiar de una pendiente a la otra)}\\
t_{jk}&=t_{djk}-\tfrac12t_j-\tfrac12t_k &&\text{(lo que queda para el tramo lineal)}
\end{aligned}
$$

**Primer y último segmento.** El blend arranca o termina en reposo, y su duración sale de una cuadrática:
$$
\begin{aligned}
&\ddot\theta_1=\operatorname{sgn}(\theta_2-\theta_1)|\ddot\theta_1|,\quad t_1=t_{d12}-\sqrt{t_{d12}^2-\frac{2(\theta_2-\theta_1)}{\ddot\theta_1}},\quad \dot\theta_{12}=\frac{\theta_2-\theta_1}{t_{d12}-\frac12t_1},\quad t_{12}=t_{d12}-t_1-\tfrac12t_2\\
&\ddot\theta_n=\operatorname{sgn}(\theta_{n-1}-\theta_n)|\ddot\theta_n|,\quad t_n=t_{d(n-1)n}-\sqrt{t_{d(n-1)n}^2+\frac{2(\theta_n-\theta_{n-1})}{\ddot\theta_n}},\quad \dot\theta_{(n-1)n}=\frac{\theta_n-\theta_{n-1}}{t_{d(n-1)n}-\frac12t_n},\quad t_{(n-1)n}=t_{d(n-1)n}-t_n-\tfrac12t_{n-1}
\end{aligned}
$$
Lo conceptual es lo de la caja siguiente.

> [!important] Propiedades clave (lo que se pregunta)
> - **No se llega a los puntos vía** si no hay parada: el blend "corta camino" por adentro de la esquina (figura 5). Sólo se pasa exactamente por el inicio y el final.
> - Con aceleración suficientemente alta, el blend es corto y la trayectoria se acerca considerablemente al punto vía.
> - Para pasar exactamente por un punto: o se **repite el punto vía** (el robot para ahí), o se agregan **pseudo puntos vía**, uno a cada lado del original (figura 5, abajo). Así el punto original queda en la región lineal del camino que une los dos pseudo puntos, y la recta pasa por él.
> - También se puede pedir cierta velocidad en el punto vía; si el usuario no la especifica, el sistema la elige con una heurística apropiada.

---

## 6. Perfiles más suaves aún

*(No está en Craig: los perfiles armónico y cicloidal y esta comparación vienen de las diapositivas; Craig sólo trata cúbica, quíntica y blends.)*

El criterio para comparar perfiles es qué tan suave es cada derivada. Recordemos: un salto en la aceleración implica un pico infinito de **jerk** ($\dddot q$, qué tan brusco cambia la aceleración), que excita vibraciones estructurales (resonancias, ver [[T07 Control lineal#7.3 Flexibilidades no modeladas|T07 §7.3]]). Comparamos cuatro leyes de reposo a reposo, con desplazamiento $h=q_f-q_0$ y duración $T$ (en la figura: $h=10$, $T=8$), y $s=t/T$:
$$
\begin{aligned}
\text{Cúbica:}\quad & q=h\,(3s^2-2s^3)\\
\text{Quíntica:}\quad & q=h\,(10s^3-15s^4+6s^5)\\
\text{Armónica:}\quad & q=\tfrac h2\left(1-\cos\tfrac{\pi t}{T}\right)\\
\text{Cicloidal:}\quad & q=h\left(\tfrac tT-\tfrac1{2\pi}\sin\tfrac{2\pi t}{T}\right)
\end{aligned}
$$

![[m06_fig06.png|700]]
*Figura 6: Comparación de perfiles (recalculados; las diapositivas muestran cúbica, armónica y cicloidal). Sobre cada gráfico: valor máximo absoluto.*

> [!tip] Cómo leer la comparación
> - **Cúbica**: aceleración lineal que no arranca en cero ⇒ salto de aceleración al inicio y al final. La de menor velocidad pico ($1{,}5\,h/T$).
> - **Armónica** (coseno): velocidad senoidal suave ($1{,}57\,h/T$), pero la aceleración también arranca en un valor no nulo ($\pi^2h/2T^2$) ⇒ mismo problema que la cúbica.
> - **Cicloidal**: la aceleración es un seno que arranca y termina en cero ⇒ aceleración continua, sin saltos. El costo es mayor velocidad pico ($2\,h/T$).
> - **Quíntica**: también tiene aceleración nula en los extremos ($1{,}875\,h/T$); es la que usa `jtraj`.
>
> **Regla general:** cuanto más suave el perfil, mayores los picos de velocidad y aceleración para el mismo $h$ y $T$.

> [!warning] Ojo al leer la fila del jerk
> Muestra sólo la parte continua. En la cúbica y la armónica faltan los **impulsos** (jerk infinito) de los extremos, donde la aceleración salta: por eso parecen tener el jerk más chico, cuando en realidad son las más bruscas.

---

## 7. Trayectorias en espacio cartesiano

### 7.1 Línea recta

- Se podría lograr un objetivo cartesiano (por ejemplo, una recta) usando trayectorias articulares con una grilla muy fina de puntos vía calculados con cinemática inversa. Funciona, pero es computacionalmente costoso.
- Las trayectorias cartesianas pueden ser más convenientes y eficientes: se interpola directamente la pose de $\{T\}$.
- Para líneas rectas manteniendo la orientación se usan los mismos esquemas que en espacio articular (cúbicas, blends parabólicos, quínticas…) pero aplicados a las coordenadas cartesianas $x,y,z$.
- Para la orientación hay un problema: **no se pueden interpolar elemento a elemento las matrices de rotación**, porque el resultado intermedio deja de ser ortonormal (no es una rotación). La interpolación debe respetar las restricciones de ortogonalidad.

### 7.2 Caso general — representación ángulo-eje

Soluciones para la orientación:
- Interpolar ángulos de Euler y recién después convertirlos a matriz: como cualquier terna de ángulos da una rotación válida, se garantiza la ortogonalidad.
- Usar la representación ángulo/eje ([[T01 Descripciones espaciales#6.4 Ángulo–eje (Rodrigues)|T01]]) combinada con la posición, para obtener una descripción interpolable de $6\times1$:
$$
{}^S\chi_A=\begin{bmatrix}{}^SP_{A\,ORG}\\ {}^SK_A\end{bmatrix},\qquad {}^SK_A={}^S\hat K_A\,\theta_{SA}
$$
donde ${}^SP_{A\,ORG}$ es la posición del origen de $\{A\}$ en la terna estación y ${}^SK_A$ es la orientación ángulo/eje: un vector cuya dirección es el eje de rotación $\hat K$ y cuyo módulo es el ángulo $\theta_{SA}$. Interpolando las 6 componentes de $\chi$ se logra variar uniformemente posición y orientación.

![[m06_fig07.png|380]]
*Figura 7: (Craig fig. 7.11) Elección de la representación ángulo-eje que minimiza la rotación total entre $\{A\}$ y $\{B\}$.*

> [!warning] La representación ángulo/eje no es única
> Rotar $\theta$ alrededor de $\hat K$ es lo mismo que rotar $\theta+n\,360°$:
> $$({}^S\hat K_A,\ \theta_{SA})=({}^S\hat K_A,\ \theta_{SA}+n\,360°)$$
> Entonces para $\{B\}$ hay infinitos vectores posibles ${}^SK_B(n)$ ($n=0,\pm1,\pm2,\dots$, todos sobre la misma recta en la figura 7). Al ir de $\{A\}$ a un punto vía $\{B\}$ hay que **minimizar la rotación total**: se elige el $n$ tal que $\left|{}^SK_B(n)-{}^SK_A\right|$ sea mínimo (en la figura, $n=-1$). Si no, el robot podría dar una vuelta innecesaria.

### 7.3 Problemas geométricos de las trayectorias cartesianas

Como el camino se fija en el espacio cartesiano y recién después se convierte a articulaciones, el software tiene que detectar:

![[m06_fig08.png|650]]
*Figura 8: (Craig figs. 7.12, 7.13 y 7.14) Tres problemas típicos.*

1. **Puntos intermedios inalcanzables / obstáculos** (fig. 7.12): A y B están en el espacio de trabajo, pero la recta que los une pasa por una zona que el robot no alcanza (por ejemplo, muy cerca de la base). En espacio articular este problema no existe. En el TP Final se evita con un círculo prohibido alrededor de la base.
2. **Velocidades altas cerca de las singularidades** (fig. 7.13): si la recta pasa cerca de una singularidad, $\dot\Theta=J^{-1}\nu$ explota: alguna articulación necesitaría velocidad enorme para mantener la velocidad cartesiana constante. Los motores saturan y el robot se desvía.
3. **Cambios de configuración arbitrarios irrealizables** (fig. 7.14): el punto inicial es alcanzable en una solución de la cinemática inversa (por ejemplo, codo arriba) y el final sólo en otra (codo abajo). Para pasar de una a otra habría que atravesar configuraciones que el camino recto no permite.

---

## 8. Funciones del Toolbox de Corke

*(No está en Craig: Robotics Toolbox de P. Corke, diapositivas de clase.)*
- `jtraj`: polinomios de 5.º orden (quínticas) en espacio articular. En realidad interpola cualquier vector que se le pase (no sólo ángulos).
- `ctraj`: interpolación de trayectoria cartesiana entre dos matrices homogéneas (posición en línea recta, orientación interpolada de forma consistente).

```matlab
t = 0:0.05:2;                     % vector de tiempo
[q, qd, qdd] = jtraj(q0, qf, t);  % quintica articular: posicion, vel., acel.
T = ctraj(T0, Tf, length(t));     % trayectoria cartesiana entre T0 y Tf (SE3)
q = robot.ikine(T);               % luego cinematica inversa punto a punto
```

---

## 9. Ejercicio resuelto

> [!example] Enunciado A (blend simple)
> Una articulación va de $15^\circ$ a $75^\circ$ en $t_f=3$ s con blends parabólicos de $\ddot\theta=40$ °/s². Calcular $t_b$ y la velocidad del tramo recto, y verificar.
> 1. ¿Alcanza la aceleración? Mínima: $4\cdot60/3^2=26{,}7$ °/s² $<40$ ✔.
> 2. $t_b=\dfrac32-\dfrac{\sqrt{40^2\cdot9-4\cdot40\cdot60}}{2\cdot40}=1{,}5-\dfrac{\sqrt{14400-9600}}{80}=1{,}5-\dfrac{69{,}3}{80}=0{,}634$ s.
> 3. Velocidad del tramo recto: $\ddot\theta\,t_b=40\cdot0{,}634=25{,}4$ °/s.
> 4. Verificación sumando lo recorrido: blend $\tfrac12\cdot40\cdot0{,}634^2=8{,}0^\circ$; recta $25{,}4\cdot(3-2\cdot0{,}634)=43{,}9^\circ$; blend final $8{,}0^\circ$. Total $59{,}9^\circ\approx60^\circ$ ✔.

> [!example] Enunciado B (varios puntos vía)
> Puntos $\theta_1=10^\circ$, $\theta_2=35^\circ$, $\theta_3=25^\circ$; duraciones pedidas $t_{d12}=2$ s, $t_{d23}=1$ s; todas las aceleraciones de blend $|\ddot\theta|=50$ °/s².
> 1. **Primer tramo**: $\ddot\theta_1=+50$; $t_1=2-\sqrt{4-2\cdot25/50}=2-\sqrt3=0{,}268$ s; $\dot\theta_{12}=\dfrac{25}{2-0{,}134}=13{,}4$ °/s.
> 2. **Último tramo**: $\ddot\theta_3=\operatorname{sgn}(35-25)\cdot50=+50$; $t_3=1-\sqrt{1+2(25-35)/50}=1-\sqrt{0{,}6}=0{,}225$ s; $\dot\theta_{23}=\dfrac{-10}{1-0{,}113}=-11{,}3$ °/s.
> 3. **Blend del medio**: la velocidad pasa de $+13{,}4$ a $-11{,}3$ → tiene que frenar: $\ddot\theta_2=-50$; $t_2=\dfrac{-11{,}3-13{,}4}{-50}=0{,}493$ s.
> 4. **Tramos rectos**: $t_{12}=2-0{,}268-\tfrac12\,0{,}493=1{,}485$ s; $t_{23}=1-0{,}225-\tfrac12\,0{,}493=0{,}528$ s.
> 5. **Chequeo**: $0{,}268+1{,}485+0{,}493+0{,}528+0{,}225=3{,}0$ s $=t_{d12}+t_{d23}$ ✔.

> [!example]- Preguntas de examen típicas
> 1. Coeficientes de una cúbica (con y sin velocidades de borde) y gráficos de $\theta,\dot\theta,\ddot\theta$.
> 2. Calcular $t_b$ y la aceleración mínima de un blend.
> 3. ¿Por qué el blend no pasa por el punto vía? ¿Cómo forzarlo?
> 4. Ventajas y problemas de planificar en cartesiano.
