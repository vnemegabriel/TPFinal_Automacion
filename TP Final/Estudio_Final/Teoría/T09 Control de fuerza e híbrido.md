---
tags: [automacion, teoria, segundo-parcial]
fuente: "Clase 11 · Craig cap. 11 · Marco teórico 2do parcial, Parte IV"
---
# T09 · Control de fuerza
*Basado en la clase 11 ("Un esquema simplificado para la realización de tareas en relación al entorno del manipulador") y en Craig, Introduction to Robotics, cap. 11.*

← [[T08 Control no lineal y cartesiano]] · ↑ [[00 Índice Automación Industrial|Índice]] · → [[T10 Estabilidad Lyapunov y LaSalle]]

---

## 1. Motivación

El control de posición ([[T07 Control lineal|T07]], [[T08 Control no lineal y cartesiano|T08]]) es adecuado mientras el robot se mueve por el aire. Pero cuando el efector **toca el entorno**, controlar sólo posición puede no alcanzar. Ejemplo de Craig: un robot que lava un vidrio con una **esponja** puede regular la fuerza controlando la posición, porque la esponja es blanda (convierte un error de posición en una fuerza chica). Si en cambio raspa pintura con una **espátula rígida**, cualquier error de posición del vidrio o del robot hace que, o rompa el vidrio, o pase por el aire sin tocarlo. Lo razonable es no especificar la posición del plano del vidrio, sino una **fuerza normal** a la superficie.

Además, en tareas de ensamble medir y controlar fuerzas permite extender la precisión efectiva del robot: pequeñas variaciones de posición relativa generan grandes fuerzas de contacto entre piezas rígidas, así que "sentir" la fuerza equivale a medir la posición relativa muy finamente.

---

## 2. Modelo de tareas parcialmente restringidas

> [!abstract] Resumen del marco
> - Se divide la tarea en grados de libertad sobre una terna de la tarea (**terna de restricción**) $\{C\}$.
> - En cada grado de libertad: **o bien** se controla velocidad (posición) **o bien** se controla fuerza, **nunca las dos**.
> - "Velocidad" y "fuerza" se entienden en sentido amplio: pueden ser velocidad angular o torque (par de fuerzas).

### 2.1 Restricciones naturales y superficie generalizada

Cada tarea se descompone en subtareas, cada una definida por una situación de contacto particular. Para cada subtarea se define una **superficie generalizada** de contacto del efector, y a ella va adosada una terna $\{C\}$. Con respecto a esa superficie:
- a lo largo de las **normales** hay restricciones de **posición** (velocidad): el efector no puede atravesar la superficie;
- a lo largo de las **tangentes** hay restricciones de **fuerza**: si no hay rozamiento, no se puede "empujar" tangencialmente.

Así quedan particionados los grados de libertad de manera **ortogonal**: en la dirección en la que se controla fuerza no se controla velocidad, y recíprocamente.

Estas son las **restricciones naturales**: aparecen solas, por la geometría y mecánica del contacto, y no tienen nada que ver con lo que queremos hacer. Las de posición se escriben como componentes de velocidad nulas, ${}^Cv=0$, ${}^C\omega=0$ (es más simple que escribir la posición); las de fuerza como componentes de fuerza o momento nulas, ${}^Cf=0$, ${}^Cn=0$.

### 2.2 Restricciones artificiales

Las **restricciones artificiales** son las que nosotros imponemos para especificar el movimiento o la fuerza deseados. Para ser consistentes con las naturales:
- donde hay una restricción natural de **posición**, se especifica una artificial de **fuerza**;
- donde hay una restricción natural de **fuerza**, se especifica una artificial de **posición** (velocidad).

En cada instante, cada grado de libertad de $\{C\}$ se controla para cumplir una restricción, de posición o de fuerza. Con 6 g.d.l. siempre hay **6 naturales y 6 artificiales**.

> [!example] Ejemplos del libro (Craig figs. 11.1 y 11.2)
> Los valores deseados se escriben con nombres propios ($\omega_{des}$, $f_{des}$) para no confundirlos con otras letras de la materia.
>
> **(a) Giro de la manivela.** $\{C\}$ está fija a la manivela y gira con ella, con ${}^C\hat X$ apuntando al pivote; $r$ es el radio de la manivela. La mano agarra el mango (que gira libre sobre su eje) con rozamiento suficiente.
>
> | Naturales | Artificiales |
> |---|---|
> | ${}^Cv_x=0,\ {}^Cv_z=0$ (la manivela no se estira ni sale del plano) | ${}^Cv_y=r\,\omega_{des}$ (girar a velocidad $\omega_{des}$) |
> | ${}^C\omega_x=0,\ {}^C\omega_y=0$ (no puede inclinar la manivela) | ${}^C\omega_z=\omega_{des}$ |
> | ${}^Cf_y=0$ (el mango gira libre) | ${}^Cf_x=0,\ {}^Cf_z=0$ |
> | ${}^Cn_z=0$ (el mango gira libre sobre su eje) | ${}^Cn_x=0,\ {}^Cn_y=0$ |
>
> **(b) Giro del destornillador.** $\{C\}$ en la punta, ${}^C\hat Z$ a lo largo del destornillador, ${}^C\hat Y$ a lo largo de la ranura.
>
> | Naturales | Artificiales |
> |---|---|
> | ${}^Cv_x=0,\ {}^Cv_z=0$ (las paredes de la ranura y el tornillo lo frenan) | ${}^Cv_y=0$ |
> | ${}^C\omega_x=0,\ {}^C\omega_y=0$ (no puede inclinarse dentro de la ranura) | ${}^C\omega_z=\omega_{des}$ (girar) |
> | ${}^Cf_y=0$ (en $\hat Y$ se saldría de la ranura) | ${}^Cf_x=0,\ {}^Cf_z=f_{des}$ (empujar contra el tornillo) |
> | ${}^Cn_z=0$ (el tornillo gira con él) | ${}^Cn_x=0,\ {}^Cn_y=0$ |
>
> **Verificación de consistencia:** cada una de las 6 componentes ($v_x,v_y,v_z,\omega_x,\omega_y,\omega_z$ o sus duales $f_x,\dots,n_z$) aparece una vez como natural y su dual como artificial. Por ejemplo, $v_y$ no está restringida por la geometría (la natural es $f_y=0$), así que la artificial va en velocidad: $v_y=0$.

---

## 3. Estrategia de ensamblaje — ejemplo peg-in-hole

Se define una **secuencia** de restricciones artificiales, junto con las naturales de cada subtarea, que hace que la tarea avance como se desea: eso es la **estrategia de ensamblaje**. Debe incluir **cómo detectar** que cambió la situación de contacto, para pasar a las restricciones siguientes.

![[m06_fig22.png|560]]
*Figura 1: (Craig fig. 11.3) Secuencia de cuatro situaciones de contacto para insertar una clavija redonda (peg) en un agujero redondo. La terna $\{C\}$ va en la punta de la clavija, con ${}^C\hat Z$ hacia abajo.*

**(a) Aproximación (en el aire).** No hay contacto: no se puede hacer fuerza en ninguna dirección.
$$
\text{Natural: } {}^C\mathcal F=0\qquad\qquad \text{Artificial: } {}^C\nu=\begin{bmatrix}0&0&v_{acercamiento}&0&0&0\end{bmatrix}^T
$$
(toda una trayectoria de posición, bajando en ${}^C\hat Z$). **Transición:** se detecta contacto cuando la fuerza medida ${}^Cf_z$ supera un umbral.

**(b) Deslizando sobre la superficie** (la clavija apoyada a la izquierda del agujero).

| Natural | Artificial |
|---|---|
| ${}^Cv_z=0,\ {}^C\omega_x=0,\ {}^C\omega_y=0$ | ${}^Cv_x=v_{deslizamiento},\ {}^Cv_y=0,\ {}^C\omega_z=0$ |
| ${}^Cf_x=0,\ {}^Cf_y=0,\ {}^Cn_z=0$ | ${}^Cf_z=f_{contacto},\ {}^Cn_x=0,\ {}^Cn_y=0$ |

Se desliza en $\hat X$ apretando suavemente contra la superficie para no perder contacto. **Transición:** la clavija cae un poco en el agujero; se detecta porque la velocidad ${}^Cv_z$ se vuelve no nula (supera un umbral).

**(c) Inserción.**

| Natural | Artificial |
|---|---|
| ${}^Cv_x=0,\ {}^Cv_y=0,\ {}^C\omega_x=0,\ {}^C\omega_y=0$ | ${}^Cv_z=v_{inserción},\ {}^C\omega_z=0$ |
| ${}^Cf_z=0,\ {}^Cn_z=0$ | ${}^Cf_x=0,\ {}^Cf_y=0,\ {}^Cn_x=0,\ {}^Cn_y=0$ |

Las paredes del agujero impiden moverse lateralmente o inclinarse; se baja a velocidad de inserción dejando que las fuerzas laterales sean cero (la clavija se "auto-centra").

**(d) Final de la tarea.** Se detecta la fuerza contra el fondo del agujero (${}^Cf_z$ supera un umbral) y se termina.

> [!important] Regla para detectar transiciones
> Los cambios en las restricciones naturales siempre se detectan **observando la variable que no se está controlando**. Para pasar de (b) a (c) se controla la fuerza en $\hat Z$ y se monitorea la velocidad en $\hat Z$; para detectar el fondo en (d) se controla la velocidad en $\hat Z$ y se monitorea la fuerza en $\hat Z$. Tiene sentido: la variable controlada está "forzada" al valor que pedimos; la otra es la que reacciona al entorno.
>
> En el [[TP Final explicado#7.3 Tomar con el sensor de vacío|TP Final]] hay una versión mínima de esto: la ventosa baja controlando posición y el contacto se detecta con la variable que no se controla (el sensor de vacío).

---

## 4. El problema de control híbrido posición/fuerza

![[m06_fig23.png|420]]
*Figura 2: (Craig fig. 11.4) Los dos extremos. (a) Robot en el aire: restricción natural de fuerza cero en todas las direcciones (control de posición puro, T07–T08). (b) Robot "pegado" a la pared: restricción natural de velocidad cero en todas las direcciones (control de fuerza puro).*

En el caso intermedio (no todas restricciones de fuerza ni todas de velocidad), el **controlador híbrido posición/fuerza** debe resolver tres problemas:
1. El control de la **posición** del manipulador sobre las direcciones en las que exista una restricción natural de fuerza.
2. El control de la **fuerza** del manipulador sobre las direcciones en las que exista una restricción natural de posición.
3. Un esquema para implementar la **mezcla** arbitraria de esos modos sobre los grados de libertad ortogonales de una terna arbitraria $\{C\}$.

El problema 1 ya lo sabemos resolver. Atacamos el 2 con un sistema de 1 g.d.l. y después el 3.

---

## 5. Control de fuerza — caso 1 DOF

### 5.1 Modelo

El contacto con el entorno se modela como un **resorte de rigidez $k_e$** (el robot es rígido, el entorno "cede"). Una masa $m$ empujada por el actuador con fuerza $f$ contra ese resorte, con una perturbación desconocida $f_{pert}$ (rozamiento, *cogging* de engranajes…):

![[m06_fig24.png|340]]
*Figura 3: (Craig fig. 11.5) Sistema masa–resorte: el resorte $k_e$ representa el entorno.*

La variable a controlar es la **fuerza sobre el entorno**, $f_e$ (la fuerza en el resorte), y el error de fuerza:
$$
f_e=k_ex,\qquad e_f=f_d-f_e\tag{11.7}
$$
Dinámica:
$$
f=m\ddot x+k_ex+f_{pert}\tag{11.8}
$$
Como $x=f_e/k_e$, entonces $\ddot x=\ddot f_e/k_e$; escribiendo todo en la variable que queremos controlar:
$$
f=mk_e^{-1}\ddot f_e+f_e+f_{pert}\tag{11.9}
$$

### 5.2 Ley particionada

Es la misma estructura de siempre ([[T07 Control lineal#4. Particionamiento de la ley de control|T07 §4]]), pero ahora la "posición" es la fuerza $f_e$: el servo $f'$ es un **PD + feedforward sobre el error de fuerza**.
$$
\alpha=mk_e^{-1},\qquad \beta=f_e+f_{pert},\qquad f'=\ddot f_d+k_{vf}\dot e_f+k_{pf}e_f
$$
$$
f=mk_e^{-1}\left(\ddot f_d+k_{vf}\dot e_f+k_{pf}e_f\right)+f_e+f_{pert}\quad\Rightarrow\quad \ddot e_f+k_{vf}\dot e_f+k_{pf}e_f=0\tag{11.10, 11.11}
$$

### 5.3 Qué hacemos con la perturbación

Suponer que conocemos $f_{pert}$ es una idealización: no se puede usar en la ley. Entonces hay que elegir otro $\beta$. Hay dos opciones, y las comparamos viendo **cuánto error de fuerza queda en estado estacionario**.

**Paso 1: las dos ecuaciones en estado estacionario.** Con la fuerza deseada constante y todo asentado, las derivadas son cero ($\ddot f_d=\dot e_f=\ddot f_e=0$).
- **Planta** (11.9): $f=mk_e^{-1}\ddot f_e+f_e+f_{pert}\;\Rightarrow\;f=f_e+f_{pert}$. El actuador sostiene la fuerza contra el entorno más la perturbación.
- **Controlador**: $f=\alpha f'+\beta$ con $\alpha=mk_e^{-1}$ y $f'=\ddot f_d+k_{vf}\dot e_f+k_{pf}e_f\Rightarrow f'=k_{pf}e_f$. Entonces
$$
f=mk_e^{-1}k_{pf}\,e_f+\beta.
$$
El factor $mk_e^{-1}k_{pf}$ es el que convierte el error de fuerza en fuerza del actuador. Como $k_e$ (rigidez del entorno) es enorme, ese factor es **chico**.

**Paso 2: igualar planta y controlador** ($f$ es la misma): $\;f_e+f_{pert}=mk_e^{-1}k_{pf}\,e_f+\beta$. Ahora probamos los dos $\beta$ ($\beta$ no desaparece: es el último término).

- **Opción 1: $\beta=f_e$** (lo ideal sin la perturbación):
$$
f_e+f_{pert}=mk_e^{-1}k_{pf}\,e_f+f_e\;\Rightarrow\;e_f=\frac{f_{pert}}{mk_e^{-1}k_{pf}}\tag{11.12}
$$
El $f_e$ de $\beta$ se cancela con el de la planta. Lo único que queda para "pelear" contra la perturbación es el término de servo $mk_e^{-1}k_{pf}\,e_f$, y como ese factor es chico, hace falta un error **grande**.
- **Opción 2: $\beta=f_d$** (feedforward de la fuerza deseada):
$$
f_e+f_{pert}=mk_e^{-1}k_{pf}\,e_f+f_d\;\Rightarrow\;f_{pert}=mk_e^{-1}k_{pf}\,e_f+\underbrace{(f_d-f_e)}_{e_f}\;\Rightarrow\;e_f=\frac{f_{pert}}{1+mk_e^{-1}k_{pf}}\tag{11.13}
$$
Ahora no se cancela nada: como $\beta=f_d$ y la planta tiene $f_e$, su diferencia **es el propio error**. El error aparece "gratis" con ganancia 1, además de la del servo.

Como el entorno suele ser muy rígido ($k_e$ grande), **$mk_e^{-1}k_{pf}$ es chico** y la opción 2 es mucho mejor (si ese factor tiende a 0, la opción 1 da error infinito y la 2 da $e_f\to f_{pert}$). La ley sugerida es entonces
$$
f=mk_e^{-1}\left(\ddot f_d+k_{vf}\dot e_f+k_{pf}e_f\right)+f_d\tag{11.14}
$$

![[m06_fig25.png|500]]
*Figura 4: (Craig fig. 11.6) Lazo de control de fuerza para el sistema masa–resorte, con feedforward de $f_d$.*

### 5.4 Esquema práctico (final)

Dos consideraciones prácticas cambian la implementación:
1. Las trayectorias de fuerza suelen ser **constantes** (se quiere apretar con cierta fuerza fija), así que $\dot f_d=\ddot f_d=0$.
2. La fuerza medida es **ruidosa**: derivarla numéricamente para obtener $\dot f_e$ es mala idea. Pero como $f_e=k_ex$, se tiene $\dot f_e=k_e\dot x$, y la velocidad sí se mide bien. Entonces $\dot e_f=-\dot f_e=-k_e\dot x$.

Reemplazando en (11.14): $mk_e^{-1}\left[k_{vf}(-k_e\dot x)+k_{pf}e_f\right]=m\left[k_{pf}k_e^{-1}e_f-k_{vf}\dot x\right]$, y queda

> [!important] Ley práctica de control de fuerza
> $$f=m\left[k_{pf}k_e^{-1}e_f-k_{vf}\dot x\right]+f_d\tag{11.15}$$
> Es un **PD sobre el error de fuerza** (parte P: $k_{pf}k_e^{-1}e_f$; parte D: $-k_{vf}\dot x$, la derivada del error escrita con la velocidad) más el feedforward $f_d$.

![[m06_fig26.png|620]]
*Figura 5: (Craig fig. 11.7) Sistema práctico de control de fuerza.*

> [!tip] Cómo leer el lazo final
> El error de fuerza, escalado por $k_{pf}/k_e$, genera una **consigna de velocidad** para un lazo interno de velocidad de ganancia $k_{vf}$: si falta fuerza, el robot avanza hacia el entorno; cuando la fuerza llega a $f_d$, se detiene. El problema que queda es que $k_e$ aparece en la ley y suele ser desconocida (y variable); en general se asume alta y se eligen ganancias robustas frente a sus variaciones. Algunos controladores agregan un término integral.

### 5.5 Dinámica del lazo práctico y elección de ganancias de fuerza

*(No está en Craig: derivación agregada a partir de la ley (11.15).)*

Vale la pena ver qué ecuación de error resulta con la ley práctica, porque ahí aparece $k_e$ y eso guía la elección de ganancias. Partimos de la planta escrita en fuerza, $f=\frac{m}{k_e}\ddot f_e+f_e$ (sin perturbación), y de la ley $f=\frac{m}{k_e}k_{pf}(f_d-f_e)-\frac{m}{k_e}k_{vf}\dot f_e+f_d$ (usando $k_e\dot x=\dot f_e$). Igualando y multiplicando por $k_e/m$:
$$
\ddot f_e+k_{vf}\dot f_e+\left(\frac{k_e}{m}+k_{pf}\right)f_e=\left(\frac{k_e}{m}+k_{pf}\right)f_d.
$$

> [!important] Consecuencias
> - En estado estacionario $f_e=f_d$: no hay error (sin perturbaciones).
> - La "rigidez" del lazo de fuerza es $\omega_n^2=k_e/m+k_{pf}$: **el entorno aporta la mayor parte**. Para amortiguamiento crítico, $k_{vf}=2\sqrt{k_e/m+k_{pf}}$. Es la elección del [[TP Control explicado#5. Elección de ganancias|TP Control]].
> - Cuanto más rígida la pared, más rápida (y más difícil de simular) es la dinámica de contacto: hace falta un paso de integración chico o un solver para sistemas rígidos.
> - Si el robot arranca sin contacto ($f_e=0$), la ley lo lleva hacia la pared con velocidad $\dot x\approx\left(f_d/m+k_{pf}f_d/k_e\right)/k_{vf}$, que con $k_e$ grande es muy baja: conviene arrancar cerca de la pared.

---

## 6. El esquema de control híbrido

### 6.1 Manipulador cartesiano alineado con la terna C

Supongamos un robot de 3 articulaciones prismáticas alineadas con $\hat X,\hat Y,\hat Z$ de $\{C\}$, cada eslabón de masa $m$, sin rozamiento, y en contacto con una superficie de rigidez $k_e$ cuya normal es $-{}^C\hat Y$. La solución es obvia: las articulaciones en $\hat X$ y $\hat Z$ se controlan con el controlador de posición (masa unitaria, [[T07 Control lineal|T07]]) y la de $\hat Y$ con el controlador de fuerza recién visto.

Para poder cambiar qué dirección es de fuerza y cuál de posición, se construye el controlador con **ambos lazos para los tres ejes** (se dan trayectorias completas de posición y de fuerza) y se agregan dos matrices que actúan como **llaves selectoras**:
- $S$: diagonal con unos y ceros. Un 1 en $S$ ⇒ ese g.d.l. se controla en **posición**.
- $S'=I-S$: tiene los unos y ceros invertidos. Un 1 en $S'$ ⇒ control de **fuerza**.

En cada g.d.l. siempre hay exactamente una componente controlada; la otra (y su error) se **ignora**. Por ejemplo, en un eje bajo control de fuerza se ignoran los errores de posición. $S$ y $S'$ van cambiando de acuerdo a la secuencia de ensamblaje.

![[m06_fig27.png|500]]
*Figura 6: (Craig fig. 11.10) Esquema híbrido: $S$ y $S'$ seleccionan, en cada dirección de $\{C\}$, la ley de posición o la de fuerza según las restricciones.*

> [!example] Ejemplo 11.2
> ![[m06_ej112.png|260]]
> Encuentre $S$ y $S'$ para la situación de la figura (Craig fig. 11.9), con los movimientos en la dirección ${}^C\hat Y$ restringidos por la superficie de reacción.
>
> Como las componentes $\hat X$ y $\hat Z$ se van a controlar por posición, introducimos unos en la diagonal de $S$ en esos dos lugares: el servo de posición se activa en esas direcciones y se sigue la trayectoria; se ignora cualquier entrada de posición en $\hat Y$. $S'$ tiene los unos y ceros invertidos:
> $$S=\begin{bmatrix}1&0&0\\0&0&0\\0&0&1\end{bmatrix},\qquad S'=\begin{bmatrix}0&0&0\\0&1&0\\0&0&0\end{bmatrix}\tag{11.16}$$

### 6.2 Manipulador general — esquema cartesiano completo

Para un robot cualquiera se combina el esquema híbrido con el desacoplamiento cartesiano ([[T08 Control no lineal y cartesiano#5.4 Desacoplamiento cartesiano (Jacobiano traspuesto con modelo)|T08 §5.4]]): usando la dinámica en espacio cartesiano (escrita en $\{C\}$), el robot real más el modelo se comportan como masas unitarias independientes alineadas con $\{C\}$, que es exactamente la situación del manipulador cartesiano ideal. Entonces:

> [!important] Controlador híbrido para un manipulador general
> $$F=M_x(\Theta)\Big[S\cdot(\text{ley de posición})+S'\cdot(\text{ley de fuerza})\Big]+S'F_d+V_x(\Theta,\dot\Theta)+G_x(\Theta),\qquad \tau=J^T(\Theta)\,F$$
> con la ley de posición $\ddot\chi_d+K_v\dot E+K_pE$ (**PD + feedforward** sobre el error de posición) y la ley de fuerza (**PD** sobre el error de fuerza) $K_e^{-1}\left(K_{pf}E_f+K_{vf}\dot E_f\right)$ (en la práctica, $K_e^{-1}K_{pf}E_f-K_{vf}\dot\chi$, como en (11.15)).

Comparando con (11.14): la masa $m$ ahora la pone $M_x$ y el feedforward $+f_d$ es el término $S'F_d$. Los errores se calculan en $\{C\}$: la cinemática incluye la transformación a $\{C\}$ y las fuerzas medidas también se transforman a $\{C\}$. Si $\{C\}$ está girada respecto de la base, la selección se escribe en la base como $S={}^0_CR\,\mathrm{diag}(s_i)\,{}^0_CR^T$ (ver la deducción en el [[TP Control explicado#3. La pared y la terna C|TP Control]]).

![[m06_fig28.png|560]]
*Figura 7: (Craig figs. 11.11 y 11.12) Esquema cartesiano completo del controlador híbrido para un manipulador general (arriba a la derecha, recordatorio del desacoplamiento cartesiano). Por simplicidad no se muestra el lazo de velocidad.*

### 6.3 Rigidez variable e impedancia

Control de posición puro = servo de **rigidez infinita** (rechaza toda fuerza de perturbación); control de fuerza puro = **rigidez cero** (mantiene la fuerza sin importar la posición). Entre ambos extremos se puede pedir una rigidez intermedia: dentro del esquema híbrido basta usar control de posición bajando $K_p$ en esa dirección (y $K_v$ para seguir crítico).

Una buena regla: que el efector tenga una rigidez **aproximadamente inversa a la del entorno**. Donde el entorno es rígido (una pared), el robot tiene que ser blando (controlar fuerza), porque un error de posición chico daría fuerzas enormes. Donde el entorno no se opone (aire, deslizar a lo largo), el robot tiene que ser rígido (controlar posición), porque nada lo va a guiar. Eso es controlar la **impedancia mecánica** del efector.

> [!note] En la industria (complemento)
> El control híbrido verdadero prácticamente no existe en robots industriales (cómputo, parámetros del modelo, sensores de fuerza robustos y dificultad para especificar estrategias). Lo que se usa es **compliancia pasiva**: por ejemplo el dispositivo **RCC** (*remote center compliance*), un "resorte" de 6 g.d.l. (elastómeros o resortes) entre la muñeca y la pinza, diseñado para que su centro de compliancia quede cerca de la punta de la pieza. Si la clavija entra corrida o torcida, las fuerzas de contacto la desplazan y la giran alrededor de ese punto y se auto-alinea con el agujero, sin sensores ni control. En algunos robots hay control de rigidez o *force sensing* simple (detectar contacto, guardar fuerza máxima). La copa de silicona de la ventosa del TP Final es una compliancia pasiva chiquita (~1 mm en $z$).

---

## 7. Ejercicio resuelto

> [!example] Enunciado A (restricciones)
> Un robot pasa un trapo apoyado sobre una mesa horizontal, apretando con 5 N y moviéndose en línea recta a 0,1 m/s. Escribir las restricciones naturales y artificiales (sólo fuerzas y velocidades lineales; giros bloqueados).
> - Terna $\{C\}$ en el trapo: $\hat Z$ normal a la mesa (hacia arriba), $\hat X$ en la dirección de avance.
> - **Naturales** (las impone la mesa): $v_z=0$ (no puedo atravesarla), $f_x=0$, $f_y=0$ (sin rozamiento no puedo empujar a lo largo).
> - **Artificiales** (las pido yo, en la variable dual): $f_z=-5$ N (empujar hacia abajo), $v_x=0{,}1$ m/s, $v_y=0$.
> - Matrices de selección en $\{C\}$: $S=\mathrm{diag}(1,1,0)$ (posición en $x,y$), $S'=\mathrm{diag}(0,0,1)$ (fuerza en $z$).

> [!example] Enunciado B (fuerza 1 DOF)
> $m=1$ kg, $k_e=1000$ N/m, $k_{pf}=100$, perturbación constante $f_{pert}=2$ N. Comparar el error estacionario de las dos opciones de $\beta$ y elegir $k_{vf}$.
> 1. $mk_{pf}/k_e=1\cdot100/1000=0{,}1$.
> 2. Opción 1 ($\beta=f_e$): $e_f=2/0{,}1=20$ N. ¡Diez veces la perturbación!
> 3. Opción 2 ($\beta=f_d$): $e_f=2/1{,}1=1{,}82$ N.
> 4. Dinámica: $\omega_n^2=k_e/m+k_{pf}=1100\Rightarrow\omega_n=33{,}2$ rad/s; crítico: $k_{vf}=2\cdot33{,}2=66{,}3$. Se establece en $\approx5{,}8/33{,}2=0{,}17$ s.

> [!example]- Preguntas de examen típicas
> 1. Restricciones naturales y artificiales de una tarea (manivela, destornillador, limpiar una superficie).
> 2. Estrategia peg-in-hole y cómo se detectan las transiciones.
> 3. Ley de fuerza 1 DOF: por qué $\beta=f_d$ y por qué se usa $\dot x$ en vez de $\dot f_e$.
> 4. Armar $S$ y $S'$ para una pared dada.
