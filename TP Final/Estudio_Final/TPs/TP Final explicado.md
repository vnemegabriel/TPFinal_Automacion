---
tags: [automacion, tp, final, dobot]
archivos: "TPFinal_Automacion/TP Final · matlab/ · python/ · urdf/ · modelos 3D/ · GUIA_PASO_A_PASO.md · docs/ARQUITECTURA.md"
---
# TP Final · Pick & place con el Dobot Magician E6
*Explicación del final de Automación Industrial (22.90). Cada paso lleva el link a la teoría que usa.*

↑ [[00 Índice Automación Industrial|Índice]] · Teoría: [[T02 Cinemática directa y DH|T02]] · [[T03 Cinemática inversa|T03]] · [[T04 Jacobiano velocidades y fuerzas|T04]] · [[T06 Trayectorias|T06]] · [[T08 Control no lineal y cartesiano|T08]] · [[T11 Visión mapa|T11]]

> [!abstract] De qué se trata
> El robot tiene que **tomar las piezas que ve una cámara cenital y apilarlas en una esquina, sin chocar los objetos** que haya en la plancha. Una cámara saca **una foto**; la **visión** encuentra las piezas (discos blancos) y los objetos extraños (por color); un **planificador** arma un camino que pasa por arriba de lo que es bajo y rodea lo que es alto; y el Dobot E6 lleva cada pieza a la pila. En MATLAB están el **modelo** del robot (Parte 1) y la **simulación de trayectorias y control** (Parte 2).

> [!info] Antes de leer
> El final junta toda la materia: modelo del robot ([[T02 Cinemática directa y DH|T02]]–[[T05 Dinámica|T05]]), trayectorias y control ([[T06 Trayectorias|T06]]–[[T08 Control no lineal y cartesiano|T08]]) y visión ([[T11 Visión mapa|T11]]). El **Dobot Magician E6** es un brazo colaborativo chico de **6 articulaciones rotacionales** con una ventosa en la punta. Se programa desde Python mandándole comandos por red (TCP/IP), por ejemplo `MovL` (moverse en línea recta hasta un punto).

---

## 1. Qué pedía el final

La consigna tiene tres partes que recorren la materia en orden: primero modelar el robot, después moverlo y controlarlo, y por último usarlo en una tarea real con visión.

| Parte | Consigna | Dónde se resolvió |
|---|---|---|
| 1 | Tabla DH, modelo en el toolbox, modelo **simbólico** (impacto de errores de medida), límites seguros, espacio de trabajo | `matlab/dobot_e6.m`, `parte1_caracterizacion.m` |
| 2 | Control de trayectoria de un punto a otro **evitando colisiones**; postura de reposo | `parte2_trayectorias.m`, `parte2_control.m` |
| 3 | Visión desde arriba → posiciones → el robot apila **sin colisiones** en una esquina | `python/` |

> [!warning] Aclaración para el oral
> La consigna habla de "cinco ejes y un gripper", pero el E6 tiene **6 ejes rotacionales** y una ventosa. Todo se modeló con 6 grados de libertad.

---

## 2. La escena y las hipótesis de trabajo

### 2.1 Qué hay sobre la plancha

| Cosa | Forma (modelo 3D) | Color | Qué hace el robot |
|---|---|---|---|
| **Pieza** | disco Ø50 × 10 mm (`bloque_50x10`, ×4) | blanco | se toma y se apila |
| **Mesa** | disco Ø55 × 10 mm (`mesa_55x10`) | azul | **se pasa por arriba** |
| **Escalera** | Ø45, de 10 u 80 mm de alto (`escalera_45x10`, `45x80`) | roja | **siempre se rodea** |
| Objeto desconocido | cualquiera | otro color o sin color | **se rodea** (por las dudas) |

> [!note] Por qué la mesa se declara de 50 mm
> La mesa mide 10 mm, pero en la configuración se le asignó un alto de **50 mm**. Así, cuando el robot la sobrevuela, la diferencia de altura se nota a simple vista en la demostración. El programa no mide alturas (la cámara no las ve): el alto de cada objeto sale de una tabla por color (sección 5.5).

### 2.2 Hipótesis (decirlas al principio del oral)

1. Las piezas están **apoyadas, sin superponerse ni apilarse**. Como son **redondas**, no importa cómo estén giradas: la muñeca nunca gira.
2. **Nada se mueve** mientras el robot trabaja, así que alcanza con **una sola foto** al principio.
3. Los objetos extraños se reconocen por **color**, y su altura sale de una tabla (azul = mesa, rojo = escalera; desconocido = se rodea).
4. La cámara está quieta. Si se mueve, se recalibra.

### 2.3 Área de trabajo

El área es de **500 × 300 mm**, con el origen en la plancha en (regla de abajo 0, regla del costado 10 cm). La **pila** va en la esquina de **arriba a la izquierda**, centrada en $(30, 30)$ mm, en una zona de 60 × 60 mm: es la única esquina a la que el robot llega bien. La esquina de **abajo a la izquierda queda fuera del alcance** del robot; las piezas que caen ahí se saltean (sección 7.3).

---

## 3. Parte 1 Modelo del Dobot E6

### 3.1 Tabla DH

Los parámetros se sacaron del **URDF oficial** del fabricante (el archivo que describe la geometría del robot), porque tiene las medidas exactas. Están en convención **DH estándar**:

| Eje | $d$ (mm) | $a$ (mm) | $\alpha$ | offset |
|---|---:|---:|---:|---:|
| J1 | 166,80 | 0 | $+\pi/2$ | $-\pi/2$ |
| J2 | 0 | 189,06 | 0 | $+\pi/2$ |
| J3 | 0 | 160,00 | 0 | 0 |
| J4 | 86,00 | 0 | $+\pi/2$ | $+\pi/2$ |
| J5 | 101,00 | 0 | $-\pi/2$ | 0 |
| J6 | 47,00 | 0 | 0 | 0 |

Herramienta (ventosa): `robot.tool = transl(0,0,65)`.

> [!tip] Cómo leer la tabla
> - Es **DH estándar**, no la modificada de Craig: cada terna se pega al eje de la articulación **siguiente** y el orden de los cuatro movimientos es $R_Z(\theta)\,D_Z(d)\,D_X(a)\,R_X(\alpha)$. Las dos convenciones describen el mismo robot; ver [[T02 Cinemática directa y DH#4. DH estándar vs. modificada (¡importante para el TP Final!)|T02 §4]].
> - **J2 y J3** son el "hombro" y el "codo": ejes paralelos ($\alpha=0$) con eslabones $a_2$ y $a_3$. Es el mismo RR planar de toda la materia ([[T02 Cinemática directa y DH#6. Ejemplo resuelto brazo planar RR (el de toda la materia)|T02 §6]]), pero en un plano vertical.
> - **J4, J5, J6** forman la muñeca: $\alpha=\pm\pi/2$ quiere decir ejes perpendiculares.
> - Los **offsets** hacen coincidir el cero de DH con el cero mecánico del robot.

### 3.2 Verificaciones del modelo

Un modelo sólo sirve si se verifica ([[T02 Cinemática directa y DH#9. Verificar un modelo|T02 §9]]). Se hicieron tres comprobaciones:
1. **Modelo DH vs. URDF**: en 5 poses al azar se compara la posición de la brida del modelo DH con la que da el URDF (`importrobot` + `getTransform`). Coinciden (error prácticamente nulo).
2. **Directa → inversa**: `fkine(q_home)` y después `ikine` partiendo de un punto cercano ([[T03 Cinemática inversa|T03]]); el error en posición da ≈ 0.
3. **Contra el robot real** (`--check-dh`): se le pide al Dobot `PositiveKin(0,…,0)` (calcula la directa sin moverse) y se compara con la fórmula del modelo en $q=0$: $X=-(d_4+d_6)$, $Z=d_1+a_2+a_3+d_5$.

### 3.3 Límites seguros y espacio de trabajo

Los límites articulares salen del URDF, y se usa una versión segura al **95 %**; velocidad máxima 120 °/s. La postura de **reposo** es `q_home = [90, -25, -85, 20, 90, 0]°` (codo arriba, ventosa hacia abajo), y la de **cámara** (`q_park`) deja el brazo fuera de la foto.

El **espacio de trabajo** se calculó por **Monte Carlo** ([[T03 Cinemática inversa#3. Existencia el espacio de trabajo|T03 §3]]): se toman 5000 configuraciones al azar dentro de los límites, se calcula la directa de cada una y se grafica la nube de puntos. La **zona segura** es la parte que cumple $z\ge z_{min}$ y $r_{min}\le r\le r_{max}$ con $r=\sqrt{x^2+y^2}$, es decir, un **anillo** alrededor de la base. En el programa (valores medidos en el lab): $r\in[80,\,470]$ mm, $z\ge75$ mm, y para tomar o soltar con la ventosa **vertical** hace falta $r\ge205$ mm (más cerca de la base, el robot no llega con esa orientación).

![[tpf_fig1.png|700]]
*Figura 1: Espacio de trabajo alcanzable (Monte Carlo) y zona segura en verde. Es de la celda simulada de MATLAB; la zona de apilado del dibujo corresponde a esa celda, no a la plancha real (ver la sección 9).*

### 3.4 Modelo simbólico y errores de medida

La consigna pregunta: **si mido mal un largo, ¿cuánto se equivoca la punta?** Para responderlo:
1. Se arma ${}^{0}_{T}T$ con las medidas como **símbolos** ($d_1,a_2,a_3,d_4,d_5,d_6,L_{tool}$).
2. Se toma la posición $p$ de la punta (última columna) y se deriva **respecto de las medidas**: $J_{param}=\partial p/\partial(d_1,\dots,L_{tool})$.
3. Se evalúa en la pose de trabajo: cada columna dice cuántos mm se corre la punta por cada mm de error en esa medida (la **sensibilidad**).
4. Con un error $e$ por parámetro: error RMS $=\sqrt{\sum_k(s_ke)^2}$ y peor caso $=\sum_k s_ke$, para $e=0{,}5;\,1;\,2$ mm.

![[tpf_fig2.png|700]]
*Figura 2: Izquierda, sensibilidad de la punta a cada medida. Derecha, error total de la punta (RMS y peor caso) para errores de 0,5, 1 y 2 mm por parámetro.*

> [!tip] La idea clave
> Es un **Jacobiano**, pero respecto de las **medidas** en vez de los ángulos ([[T04 Jacobiano velocidades y fuerzas#3. El Jacobiano|T04 §3]]): "cuánto se mueve la punta si cambio un poquito esto". Para errores chicos la relación es lineal.

---

## 4. Parte 2 Trayectorias y control

### 4.1 Trayectorias y apilado simulado (parte2_trayectorias.m)

La secuencia de apilado se arma con puntos de paso y **dos tipos de tramo** ([[T06 Trayectorias#1. Qué es una trayectoria y para qué sirve|T06 §1]]):
- **Traslados** a una altura segura con `jtraj`: interpolación en **espacio articular** con una quíntica ([[T06 Trayectorias#3. Polinomios de orden superior — la quíntica|T06 §3]], [[T06 Trayectorias#8. Funciones del Toolbox de Corke|T06 §8]]). Es rápido, suave y no tiene problemas de singularidades.
- **Bajar y subir** sobre la pieza con `ctraj`: **recta cartesiana** ([[T06 Trayectorias#7.1 Línea recta|T06 §7.1]]). Se controla la forma del camino justo donde hay riesgo de chocar.

Para `ctraj`, la cinemática inversa se resuelve punto a punto **partiendo de la solución anterior**, para que no salte de configuración (por ejemplo, de codo arriba a codo abajo). Si `ikine` falla se usa `ikcon`, otra IK numérica del toolbox que respeta los límites articulares.

En cada muestra se chequea: $z\ge z_{min}$, $r$ dentro del anillo, que la punta no entre al obstáculo, límites articulares, velocidad articular máxima y $\sigma_{min}(J)$, el menor valor singular del Jacobiano, que mide qué tan cerca se está de una singularidad ([[T04 Jacobiano velocidades y fuerzas#4. Singularidades|T04 §4]]).

![[tpf_fig3.png|700]]
*Figura 3: Esquive del obstáculo (caja roja) pasando por arriba, y perfiles articulares $q(t)$ de la secuencia.*

> [!important] Simulación vs. robot real (lo van a preguntar)
> En MATLAB las trayectorias se generan "a mano" para estudiarlas: `jtraj` equivale al comando `MovJ` del Dobot (interpolar en articular) y `ctraj` a `MovL` (recta cartesiana). En el **robot real** la trayectoria la genera el controlador del Dobot; Python sólo le manda puntos. Ahí se usa `MovL` para **todos** los tramos, incluidos los traslados, porque así el camino que recorre el robot es exactamente la recta que el planificador verificó contra obstáculos. Un `MovJ` hace un camino curvo en el espacio que no se controla.

### 4.2 Control par calculado vs PD + gravedad

El Dobot real **no deja cambiar su controlador interno**: el programa le manda puntos y él hace el control. Por eso esta parte se **simula** con el modelo dinámico del robot.

**Paso 1: el modelo dinámico** (`dobot_e6_dinamica.m`). Es la misma DH en metros más las masas, centros de masa e inercias de cada eslabón, sacados del URDF ([[T05 Dinámica|T05]]). Hay dos copias del robot:
- `nom`: lo que **cree** el controlador.
- `planta`: el robot "real", con **masas ×1,2** y una **pieza de 10 g** que el modelo no conoce. El error de modelo se pone a propósito, para ver cómo responde cada ley.

**Paso 2: la referencia.** Tramos rectos cartesianos con perfil **quíntico** (velocidad dada en los extremos, aceleración nula; ~120 mm/s), muestreados cada 2 ms ([[T06 Trayectorias#3. Polinomios de orden superior — la quíntica|T06 §3]]). La IK se resuelve cada 20 ms y se interpola entre esos puntos con una **spline** (curva suave por tramos) para tener $q_d$, $\dot q_d$ y $\ddot q_d$ cada 2 ms.

**Paso 3: replanificación.** 0,3 s después de empezar el traslado "aparece" un obstáculo. Desde la posición y velocidad actuales se agrega un punto de paso en la **esquina** de la caja agrandada (margen 25 mm) que da el camino libre más corto.

**Paso 4: las dos leyes.** Ambas usan $\omega_n=30$ rad/s con amortiguamiento crítico, así que $K_p=\omega_n^2=900$ y $K_v=2\omega_n=60$ ([[T07 Control lineal#6.1 Cómo elegir (y justificar) las ganancias|T07 §6.1]]).

| Ley | Ecuación | Teoría |
|---|---|---|
| **Par calculado** (PD + feedforward + modelo completo) | $\tau=M(q)\big(\ddot q_d+K_v\dot e+K_pe\big)+C(q,\dot q)\dot q+G(q)$ — en el código, `nom.rne(q, qd, qdd_d + Kv*ed + Kp*e)` | [[T08 Control no lineal y cartesiano#2.2 Torque computado\|T08 §2.2]]; `rne` es Newton–Euler, [[T05 Dinámica#4. Newton–Euler iterativo (el algoritmo)\|T05 §4]] |
| **PD + gravedad** | $\tau=M_0\big(K_pe+K_v\dot e\big)+G(q)$, con $M_0$ la inercia en la pose inicial (constante) | [[T08 Control no lineal y cartesiano#3.3 ¿Cómo son los controles en la práctica?\|T08 §3.3]], ec. (10.28) |

(El toolbox escribe $C(q,\dot q)\dot q$ lo que en T05 llamamos $V$.)

> [!warning] Aclaración sobre el PD + gravedad
> No es exactamente la ley de Craig 10.6 que se prueba con Lyapunov ([[T08 Control no lineal y cartesiano#4.2 Ejemplo 10.6 (Krasovski–LaSalle) — por qué funcionan los robots industriales|T08 §4.2]]). Esa prueba es para **ir a un punto fijo** con ganancias diagonales; acá se usa para **seguir una trayectoria**, y las ganancias van multiplicadas por $M_0$. Para el oral: es "un PD con ganancias escaladas por la inercia inicial más compensación de gravedad". Funciona porque las ganancias son altas y la inercia cambia poco durante el movimiento; la prueba de Craig 10.6 da la idea de por qué un PD + gravedad converge cuando el objetivo queda quieto.

**Paso 5: simulación.** La dinámica directa `planta.accel(q, qd, tau)` da la aceleración que producen esos torques en la planta, y se integra con **Euler semi-implícito** cada 2 ms: primero se actualiza la velocidad y después la posición con la velocidad **ya actualizada**,
$$
\dot q_{k+1}=\dot q_k+\ddot q_k\,\Delta t,\qquad q_{k+1}=q_k+\dot q_{k+1}\,\Delta t.
$$
Es más estable que el Euler común para sistemas mecánicos.

**Resultados:**

| | Error articular máx. | Error de la punta máx. |
|---|---|---|
| Par calculado | ~0,9° | ~4 mm |
| PD + gravedad | ~5,6° | ~11 mm |

La distancia mínima al obstáculo fue ≈ 28 mm (margen 25 mm), así que **no hubo colisión**.

> [!tip] Cómo explicar la diferencia
> El par calculado **cancela** inercia, Coriolis y gravedad con el modelo. Lo que queda es un error que cumple $\ddot e+K_v\dot e+K_pe=$ (perturbación por el modelo inexacto), la ec. (10.25) de [[T08 Control no lineal y cartesiano#3.2 Incerteza en el modelo|T08 §3.2]]; como el modelo erra sólo un 20 %, el error es chico. El PD + gravedad sólo compensa el peso y usa una inercia fija: cuando el robot acelera, el acoplamiento entre articulaciones y el cambio de inercia aparecen como error. **Para llegar a un punto** alcanza con PD + gravedad (Craig 10.6); **para seguir una trayectoria** rápido conviene el modelo completo.

---

## 5. Parte 3 Visión paso a paso

Todo está en `vision.py → detect_scene`. Cada paso es una herramienta de las clases de visión ([[T11 Visión mapa]]).

### 5.1 Calibración cámara a plancha (homografía)

La cámara ve la plancha en perspectiva, así que una distancia en píxeles no es una distancia en mm. Para pasar de una a otra se usa una **homografía** ([[Visión#Homografía]]), la transformación entre dos planos. Se hace clic en **9 cruces** de la grilla cuya posición en mm se conoce: $x=0,\,250,\,500$ y $y=0,\,150,\,300$ mm. Con 9 pares (píxel, mm) se calcula la homografía por mínimos cuadrados; el error de cada punto permite detectar un clic mal hecho (límite 0,6 mm).

Con esa homografía se genera una **vista desde arriba** a 4 píxeles por mm (`warpPerspective`): la foto queda "enderezada", y medir en ella es medir en mm de la plancha.

### 5.2 Máscara de lo blanco

Las piezas son blancas y la plancha es verde. Lo blanco es claro en los **tres** canales (R, G y B); el verde tiene R y B bajos. Por eso se usa como imagen de gris el **mínimo de los tres canales** de cada píxel, que separa mucho mejor el blanco del verde que el gris común. Después:
1. Suavizado gaussiano 5×5.
2. Umbral de **Otsu** ([[Visión#Método de Otsu]]) con un piso de 120: si no hay piezas, Otsu partiría el ruido de la plancha en dos.
3. **Morfología** ([[Visión#Morfología]]): **apertura** 7×7 (borra las líneas finas de la grilla) y **cierre** 9×9 (tapa huecos).

### 5.3 Piezas sueltas y piezas que se tocan

Se buscan las manchas blancas (contornos, [[Visión#Blobs]]) y para cada una se compara su área con la de una pieza: $n=\text{área}/\text{área de un disco de Ø50}$.

- **$0{,}75\le n<1{,}4$ y redonda → una pieza.** "Redonda" quiere decir que el círculo que la encierra no es mucho más grande que la pieza y que la mancha lo llena (así un vaso o un papel blanco no pasan por pieza). El centro sale por **momentos** ([[Visión#Momentos]]): $x_c=M_{10}/M_{00}$, $y_c=M_{01}/M_{00}$. Como es un disco, no hace falta el ángulo.
- **$1{,}4\le n<3{,}5$ → dos o tres piezas tocándose.** En la máscara son una sola mancha; la unión entre ellas **sólo se ve como un borde**. Entonces se trabaja sobre la imagen de **bordes de Sobel** ([[Visión#Detección de bordes]]) y se hace **template matching** ([[Visión#Comparación]]) con el **contorno de un círculo** del tamaño de la pieza: se busca la posición donde más borde cae sobre el círculo, se borra esa pieza y se repite. Al final se controla que los círculos encontrados cubran la mancha (al menos 85 %) y caigan adentro de ella; si no, la mancha no son piezas sino un objeto blanco.
- **Otro tamaño → no es pieza**: pasa a la lista de objetos.

### 5.4 Corrección de paralaje

La cara de arriba de la pieza está 10 mm más cerca de la cámara que la plancha, así que se ve **corrida hacia afuera** del punto que está justo debajo de la cámara (el **nadir** $N$). La corrección sale por semejanza de triángulos:
1. La cámara está a altura $H_c$ sobre la plancha. Un punto a altura $z$, cuya posición real en planta es $q$, se ve sobre la plancha donde el rayo que lo une con la cámara corta la plancha: $p=N+(q-N)\dfrac{H_c}{H_c-z}$.
2. La base de la pieza ($z=0$) no se corre; la cara de arriba ($z=h$) se corre por el factor $\dfrac{H_c}{H_c-h}=1+\dfrac{h}{H_c-h}$.
3. La mancha incluye la cara de arriba y los costados visibles, así que su centro se corre **más o menos la mitad**: factor $\approx1+\dfrac{h}{2(H_c-h)}$.
4. Para corregir se divide la distancia al nadir por ese factor:
$$
p_{corr}=N+\frac{p-N}{1+\dfrac{h}{2(H_c-h)}},\qquad h=10\text{ mm},\quad H_c=596\text{ mm},\quad N=(285,\,78)\text{ mm}.
$$
Con estos números la corrección es de ~0,8 % de la distancia al nadir: chica, pero en una pieza a 250 mm del nadir son 2 mm.

### 5.5 Objetos extraños por resta de fondo y color

1. **Resta de fondo** ([[Visión#Función diádica]]): se compara la foto con una foto de la **plancha vacía** sacada antes. Para cada píxel se toma la diferencia en el canal que más cambió, y es "objeto" si supera un **umbral fijo de 35**.
2. Se le **restan las piezas** (agrandadas 8 mm, para sacar también sus costados) y se limpia con morfología.
3. **Separación por color (HSV).** Para cada tipo conocido se buscan los píxeles con su **tono H** y suficiente **saturación** ($S\ge70$; por debajo, el píxel es blanco, gris o negro y no tiene color): azul $H\in[90,130]$ → mesa; rojo $H\in[0,12]\cup[150,180]$ → escalera (el rojo está en los dos extremos de la escala). Buscar cada color por separado hace que dos objetos pegados de distinto color queden como **dos** objetos.
4. Lo que queda sin color conocido se clasifica por **votos**: cada píxel con color vota por el tipo que contiene su tono; si ningún tipo junta más de la mitad, es un **objeto desconocido** y se rodea.
5. Cada objeto se representa con el **círculo que lo encierra** (centro y radio).

> [!note] Por qué umbral fijo y no Otsu
> Con Otsu, las piezas blancas y la escalera roja cambian tanto respecto del fondo que el umbral quedaba alto, y la **mesa azul**, que cambia menos respecto de la plancha verde, se perdía. Un umbral fijo de 35 la detecta siempre.

![[tpf_vision.jpg|720]]
*Figura 4: Resultado de la visión en el laboratorio (`debug_live.png`): tres piezas (P1–P3), la mesa azul y la escalera roja con su tipo, y la zona de la pila arriba a la izquierda.*

### 5.6 Calibración plancha a robot (ajuste afín)

Las posiciones salen en mm **de la plancha**; el robot necesita mm **de sus propios ejes**. Con el brazo en **modo arrastre** (botón "Arrastre ON" del GUI: el brazo se mueve con la mano) se apoya la ventosa en **4 cruces** de la grilla, $(5,15)$, $(5,30)$, $(20,15)$ y $(20,30)$ cm, y se lee la pose del robot (`GetPose()`).

La plancha y el plano del robot son paralelos, así que para el robot la plancha sólo está **girada, corrida (y espejada)**. Se ajusta una transformación **afín** por mínimos cuadrados:
$$
x_r=a\,x+b\,y+c,\qquad y_r=d\,x+e\,y+f.
$$
Con 4 puntos hay 8 ecuaciones y 6 incógnitas, así que el ajuste **no pasa exactamente** por todos los puntos, y el error de cada uno dice si alguno se marcó mal. Resultado: **error 0,56 mm** y **escala 0,992** ($\sqrt{|\det|}$ de la parte lineal; tiene que dar ≈ 1, porque 1 mm de plancha es 1 mm del robot).

> [!tip] Por qué afín y no otra homografía
> Una homografía tiene 8 incógnitas: con 4 puntos pasa **justo** por todos y un punto mal marcado **no se nota**. La afín tiene menos incógnitas que ecuaciones, así que los errores sí aparecen. Para la cámara sí hace falta homografía, porque ve la plancha en perspectiva.

La **altura de la mesa** se mide aparte: con la ventosa apoyada en la plancha, botón "Fijar Z mesa".

---

## 6. Parte 3 Planificador de caminos

Para cada pieza, el planificador arma la lista de **puntos de paso** (puntos vía, [[T06 Trayectorias#2.3 Cúbicas con puntos vía|T06 §2.3]]) que llevan la ventosa desde donde está hasta la pieza y de ahí a la pila. Primero decide el **camino en planta** (por dónde, visto desde arriba) y después la **altura** a la que se viaja.

### 6.1 Círculos prohibidos (lo que se rodea)

Cada objeto que no se puede sobrevolar (la escalera y los desconocidos) es un **círculo prohibido**:
$$
R_{prohibido}=r_{objeto}+r_{pieza}+20\text{ mm}.
$$
Se suma el radio de la pieza (25 mm) porque la pieza agarrada **cuelga alrededor de la ventosa**: el centro de la ventosa tiene que quedar a 25 mm más el margen del objeto para que el **borde** de la pieza no lo toque. La **base del robot** también es un círculo prohibido: así se evita el problema de los "puntos intermedios inalcanzables" cerca de la base ([[T06 Trayectorias#7.3 Problemas geométricos de las trayectorias cartesianas|T06 §7.3]]).

### 6.2 Camino en planta

1. Se prueba la **recta** de A a B. Si no corta ningún círculo, listo.
2. Si corta uno, se agrega un **punto de paso al costado del círculo**: desde el centro, perpendicular a la recta, a 1,15 radios, **por el lado más corto**. Si ese punto cae dentro de otro círculo, se prueba el otro lado.
3. Se repite lo mismo con cada uno de los dos tramos nuevos (recursivo, hasta 6 niveles).
4. Si la pieza está **pegada** a un objeto (dentro de su círculo prohibido), primero se **sale en línea recta** alejándose del centro del objeto, y recién ahí empieza el camino.

### 6.3 Altura de traslado según el camino

La altura es la mínima que deja pasar todo lo que queda **debajo del camino** (no todo lo que hay en la plancha):
$$
z=z_{mesa}+\max\big(h_{pieza},\;h_{pila},\;\text{objetos bajos debajo del camino}\big)+\underbrace{10}_{\text{pieza colgando}}+\underbrace{10}_{\text{margen}}\quad(\text{como mucho }z_{safe}=180\text{ mm})
$$
donde $h_{pila}=(n-1)\cdot10$ mm es la pila antes de soltar la pieza número $n$.

- **Qué cuenta como "debajo del camino"**: un objeto bajo (la mesa) cuenta si su círculo, agrandado por lo que pasa por arriba, toca el camino. En la **ida** (sin pieza) pasa sólo la ventosa, así que se agranda sólo el margen; en la **vuelta** (con la pieza) se suma también el radio de la pieza.
- **Ejemplo:** pasando sobre la mesa (declarada de 50 mm), $z\approx143$ mm; si el camino no pasa sobre la mesa, $z\approx103$ mm.

### 6.4 Lista final de puntos

subir → puntos de la ida → sobre la pieza → **tomar** → puntos de la vuelta → sobre la pila → **soltar**.
- Tomar a $z_{mesa}+h-1$ mm (la copa de la ventosa se aprieta 1 mm).
- Soltar a $z_{mesa}+n\,h+2$ mm (2 mm arriba de la pieza anterior).

Todos los movimientos son **`MovL`** (rectas en cartesiano): así el camino que el planificador verificó es el que el robot recorre. El perfil de velocidad de cada tramo lo genera el controlador del Dobot.

![[tpf_plan2.jpg|720]]
*Figura 5: Plan de la pieza P1 en el laboratorio (`debug_plan_2.png`). P1 está dentro del círculo prohibido de la escalera (rojo): primero sale en línea recta, rodea por el costado y después pasa **por arriba** de la mesa azul hacia la pila.*

![[tpf_plan3.jpg|720]]
*Figura 6: Plan de P3: camino casi recto a la pila, pasando por arriba de la mesa (la altura de traslado sube a ≈143 mm).*

---

## 7. Parte 3 Programa completo

### 7.1 Qué pasa al tocar EJECUTAR

```mermaid
flowchart TB
  A[Brazo a posición de cámara<br/>fuera de la foto] --> B[UNA foto]
  B --> C[Visión: piezas y objetos]
  C --> D[Reposo]
  D --> E{¿Quedan piezas?<br/>de la más cercana a la pila<br/>a la más lejana}
  E -- sí --> F[Planificador: puntos de paso]
  F --> G[Chequeo: límites seguros<br/>+ cinemática inversa del robot]
  G -- falla --> E
  G -- ok --> H[Ejecutar: subir, ir, bajar con sensor,<br/>subir, ir, bajar, soltar]
  H --> E
  E -- no --> I[Vuelve a posición de cámara]
```

Las piezas se apilan **de la más cercana a la pila a la más lejana**; cada una sube un nivel la pila.

### 7.2 Validación antes de mover

Antes de mover el robot, cada plan pasa dos controles:
- `validar_plan`: cada punto dentro de los **límites seguros de la Parte 1** (anillo $r\in[80,470]$ mm, $z\ge z_{min}$, y $r\ge205$ mm para tomar y soltar).
- `plan_ik_ok`: se le pregunta al robot la **cinemática inversa** (`InverseKin`) de cada punto, sin moverlo ([[T03 Cinemática inversa|T03]]).

Si algo falla, la pieza **se saltea** (por ejemplo, las que quedan en la esquina de abajo a la izquierda, fuera de alcance) y se sigue con la siguiente.

### 7.3 Tomar con el sensor de vacío

La cámara da $(x,y)$ pero no la altura exacta. Para tomar: se prende la ventosa y se **baja en pasos de 4,5 mm** desde medio bloque más arriba del nivel esperado, hasta que el **sensor de vacío** de la muñeca (`ToolDI(1)`) indica que la copa selló sobre la pieza. Se sube 20 mm y se vuelve a chequear que no se cayó. Si falla, se reintenta corrido ±2 mm.

> [!tip] Conexión con la teoría
> Es un **lazo cerrado simple sobre $z$**, con la misma idea que la estrategia de ensamblaje del peg-in-hole ([[T09 Control de fuerza e híbrido#3. Estrategia de ensamblaje — ejemplo peg-in-hole|T09 §3]]): se controla la posición y se detecta el contacto **mirando otra variable**, el vacío. La silicona de la copa absorbe ~1 mm: es **compliancia pasiva** (como un RCC chiquito, [[T09 Control de fuerza e híbrido#6.3 Rigidez variable e impedancia|T09 §6.3]]), sin sensor de fuerza.

---

## 8. En el laboratorio

### 8.1 Conexión

- Robot por TCP/IP en `192.168.5.1:29999`; la PC en `192.168.5.10/24`. Librería de Python **DobotTCP 1.2.0**.
- Luz **azul** = robot deshabilitado; **verde** = habilitado.

### 8.2 Todo desde lab_gui.py

Se usa la ventana de `lab_gui.py` (no DobotStudio ni `control_manual.py`):
1. **Altura de la mesa**: "Arrastre ON", apoyar la ventosa en la plancha → "Fijar Z mesa" → "Arrastre OFF".
2. **Plancha → robot**: en modo arrastre, apoyar la ventosa en cada uno de los 4 cruces y agregar el punto escribiendo lo que dicen las reglas (ej. `5,15`) → "Calcular ajuste" (cada error < 1,5 mm) → "Guardar".
3. **Cámara** (sólo si se movió): plancha vacía → "Calibrar cámara" (9 clics) → "Foto mesa vacía".
4. Poner piezas y objetos → "Probar visión" (no mueve el robot; muestra `debug_live.png`).
5. **EJECUTAR**, empezando al 10 % de velocidad y con la mano en la parada de emergencia.

Lo medido (altura de la mesa, ajuste plancha→robot) se guarda en `lab_config.json`, que pisa los valores de `config.py` al arrancar.

### 8.3 Pruebas sin robot

| Prueba | Qué verifica | Resultado |
|---|---|---|
| `test_sistema.py` | calibración, planificador, corridas simuladas | 12/12 |
| `escenas_prueba.py` | visión sobre fotos sintéticas | 8/8 |
| `gemelo_digital.py --self-test` | robot 3D simulado, escenas al azar | PASS |

![[tpf_fig5.png|640]]
*Figura 7: Gemelo digital: robot 3D simulado, cámara virtual y estado del robot.*

---

## 9. Limitaciones y pendientes (mejor decirlas antes de que pregunten)

**Limitaciones del diseño**
- Una sola foto: si algo se mueve durante la tarea, el sistema no se entera.
- La cámara **no ve alturas**: el alto de cada objeto sale de la tabla por color.
- Los objetos se representan como círculos: es conservador para objetos alargados.
- Los scripts de MATLAB trabajan sobre una **celda simulada** (distinta de la plancha real); el modelo del robot es el mismo, cambia la escena.

**Pendiente de probar en el robot real**
- Modo arrastre desde el GUI.
- Separación de objetos por color.
- Altura de traslado según el camino.
- Centrado de la ventosa al agarrar.

**Presentación** (Google Slides, 27 slides; Persona A: partes 1–2, Persona B: parte 3): falta reemplazar la figura del espacio de trabajo (slide 8), que tenía mal la zona de apilado, por la nueva `espacio_trabajo_real.png`.

---

## 10. Preguntas probables del oral

> [!question]- ¿Por qué DH estándar si en clase vimos la modificada?
> Porque se tomó del URDF oficial y el toolbox la acepta tal cual. Describen el mismo robot: cambia dónde se pega cada terna y el orden de los cuatro movimientos. Se verificó contra el URDF y contra el propio robot (`PositiveKin`).

> [!question]- ¿Qué muestra el modelo simbólico?
> La sensibilidad de la posición de la punta a cada medida, $\partial p/\partial\text{medida}$: un Jacobiano respecto de los parámetros. Con eso se acota el error de la punta para errores de medición de 0,5–2 mm.

> [!question]- ¿Cómo se evitan colisiones?
> En **altura**: se viaja a la mínima altura que pasa por encima de las piezas, la pila y los objetos bajos que quedan debajo del camino. En **planta**: los objetos altos (y la base) son círculos prohibidos agrandados por el radio de la pieza más 20 mm, y se agregan puntos de paso al costado para rodearlos. Todo con `MovL`, para que el robot siga exactamente esas rectas.

> [!question]- ¿Por qué el círculo prohibido suma el radio de la pieza?
> Porque la ventosa toma la pieza por el centro y la pieza cuelga 25 mm alrededor. Si sólo se cuidara la ventosa, el borde de la pieza chocaría el objeto.

> [!question]- ¿Qué pasa si dos piezas se tocan?
> La máscara las ve como una mancha de área ≈ 2 piezas. Se buscan con template matching de un círculo sobre los bordes de Sobel (la unión entre piezas es un borde), se encuentra una, se borra y se busca la siguiente. Al final se controla que los círculos cubran la mancha.

> [!question]- ¿Por qué Otsu sobre el mínimo de RGB, pero umbral fijo para los objetos?
> Para las piezas: lo blanco tiene los tres canales altos y el verde no, así que el mínimo separa muy bien y Otsu encuentra el umbral solo. Para los objetos: con Otsu el umbral quedaba alto por las piezas y la escalera, y la mesa azul (que cambia poco respecto del verde) se perdía; con umbral fijo de 35 no.

> [!question]- ¿Qué es la corrección de paralaje?
> La cara de arriba de la pieza está más cerca de la cámara, así que se proyecta corrida hacia afuera del nadir: un punto a altura $z$ se ve a $\frac{H_c}{H_c-z}$ veces su distancia real al nadir (semejanza de triángulos). La mancha incluye cara de arriba y costados, así que se usa el corrimiento medio, $1+\frac{h}{2(H_c-h)}$, y se divide la distancia al nadir por ese factor.

> [!question]- ¿Por qué ajuste afín para plancha → robot y no homografía?
> Porque los dos planos son paralelos: alcanza con girar, correr (y espejar). Con 4 puntos, la afín (6 incógnitas) deja ver el error de cada punto; una homografía (8 incógnitas) pasaría justo por los 4 y un punto mal marcado no se notaría. Dio 0,56 mm de error y escala 0,992.

> [!question]- ¿El robot usa par calculado?
> No: el controlador del Dobot es cerrado. El par calculado y el PD + gravedad se **simularon** con el modelo dinámico del URDF para compararlos; el programa real le manda puntos (`MovL`) al controlador del robot.

> [!question]- ¿Por qué $K_p=\omega_n^2$ y $K_v=2\omega_n$?
> Con par calculado, cada articulación queda $\ddot e+K_v\dot e+K_pe=0$. Comparando con $s^2+2\zeta\omega_ns+\omega_n^2$ y $\zeta=1$ (crítico: lo más rápido sin pasarse, importante cerca de la mesa), sale $K_p=\omega_n^2$ y $K_v=2\omega_n$.
