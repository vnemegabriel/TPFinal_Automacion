---
tags: [automacion, teoria, segundo-parcial]
fuente: "Clase 09 · Craig cap. 9 · Marco teórico 2do parcial, Parte II"
---
# T07 · Control lineal de manipuladores
*Basado en la clase 09 (Control lineal) y en Craig, Introduction to Robotics, cap. 9.*

← [[T06 Trayectorias]] · ↑ [[00 Índice Automación Industrial|Índice]] · → [[T08 Control no lineal y cartesiano]]

---

## 1. Lazo abierto vs. lazo cerrado

Modelamos el manipulador con un sensor de posición en cada articulación (a veces también de velocidad) y un actuador en cada articulación que aplica un torque al eslabón siguiente. El generador de trayectorias ([[T06 Trayectorias|T06]]) entrega $\Theta_d(t)$, $\dot\Theta_d(t)$, $\ddot\Theta_d(t)$; los actuadores reciben torques $\tau$. El sistema de control tiene que convertir lo primero en lo segundo.

![[m06_fig09.png|520]]
*Figura 1: (Craig fig. 9.1) Diagrama de bloques de alto nivel del sistema de control de un robot. Todas las líneas transportan vectores de N × 1.*

> [!note]- Repaso: cómo leer un diagrama de bloques
> Las flechas son señales; un rectángulo multiplica o procesa la señal que entra; un círculo con Σ suma, y el signo junto a cada flecha dice si suma o resta (el primero casi siempre calcula el error, deseado − medido). Una flecha que vuelve hacia atrás es la **realimentación**. La **planta** es lo que se controla (el robot) y la **ganancia** es el número por el que se multiplica el error.

**Primera idea: lazo abierto.** Usar el modelo dinámico ([[T05 Dinámica|T05]]) para calcular directamente el torque necesario sobre la trayectoria deseada:
$$
\tau=M(\Theta_d)\ddot\Theta_d+V(\Theta_d,\dot\Theta_d)+G(\Theta_d)\tag{9.1}
$$
Si el modelo fuera perfecto y no hubiera perturbaciones, el robot seguiría exactamente la trayectoria. Pero el modelo nunca es perfecto (masas, rozamientos, cargas desconocidas) y siempre hay perturbaciones. Como (9.1) depende sólo de la trayectoria deseada y no de la real $\Theta$, un error, una vez que aparece, nunca se corrige: es un esquema a lazo abierto.

**Lazo cerrado.** Se usa la realimentación de los sensores para calcular el **error de servo**:
$$
E=\Theta_d-\Theta,\qquad \dot E=\dot\Theta_d-\dot\Theta\tag{9.2}
$$
y el torque se calcula como función de ese error, de modo de reducirlo. El primer requisito de cualquier diseño es la **estabilidad** (que los errores se mantengan chicos ante trayectorias y perturbaciones moderadas); el segundo, un **desempeño** satisfactorio.

El problema es MIMO (múltiples entradas y salidas, acopladas). En este capítulo hacemos la aproximación que usa la mayoría de los fabricantes: controlar cada articulación como un sistema **SISO independiente** (una entrada, su torque; una salida, su ángulo). Para eso primero estudiamos el sistema más simple posible.

---

## 2. El sistema de segundo orden

### 2.1 Modelo y respuesta libre

Un bloque de masa $m$, unido a un resorte de rigidez $k$ y con rozamiento viscoso $b$, empujado por una fuerza $f$:
$$
m\ddot x+b\dot x+kx=f\tag{9.3}
$$

![[m06_fig10.png|560]]
*Figura 2: (Craig figs. 9.6 y 9.7) Izquierda: sistema masa–resorte–amortiguador con un actuador. Derecha: sistema a lazo cerrado; a la izquierda de la línea punteada está el controlador (computadora), a la derecha el sistema físico.*

Con $f=0$, la forma de la solución depende de las raíces de la **ecuación característica**:
$$
ms^2+bs+k=0\quad\Rightarrow\quad s_{1,2}=-\frac{b}{2m}\pm\frac{\sqrt{b^2-4mk}}{2m}\tag{9.4, 9.5}
$$

> [!note]- Repaso: de dónde sale la ecuación característica
> Se propone una solución exponencial $x=e^{st}$, con $s$ un número (real o complejo) a determinar. Al reemplazar en $m\ddot x+b\dot x+kx=0$, todos los términos tienen $e^{st}$, que nunca es cero y se simplifica: queda $ms^2+bs+k=0$. Es la misma $s$ de la transformada de Laplace, pero para esta materia no hace falta saber Laplace.

Las raíces $s_1,s_2$ son los **polos** del sistema. Hay tres casos:
- $b^2>4mk$, raíces reales distintas ⇒ **sobreamortiguado**: domina el rozamiento, respuesta lenta sin oscilar, $x(t)=c_1e^{s_1t}+c_2e^{s_2t}$.
- $b^2<4mk$, raíces complejas $s=\lambda\pm\mu i$ ⇒ **subamortiguado**: domina la rigidez, oscila con amplitud que decae, $x(t)=e^{\lambda t}(c_1\cos\mu t+c_2\sin\mu t)$.
- $b^2=4mk$, raíces reales iguales ⇒ **críticamente amortiguado**: $x(t)=(c_1+c_2t)\,e^{-\frac{b}{2m}t}$. Es la respuesta más rápida sin oscilación; casi siempre es la deseada.

![[m06_fig11.png|650]]
*Figura 3: Ubicación de los polos y respuesta desde x(0) = −1, ẋ(0) = 0 en los tres casos (Craig ejemplos 9.1, 9.2 y 9.3, figs. 9.3–9.5).*

Otra parametrización estándar: $s^2+2\zeta\omega_ns+\omega_n^2=0$, con **relación de amortiguamiento** $\zeta$ y **frecuencia natural** $\omega_n$. Para el sistema masa–resorte:
$$
\zeta=\frac{b}{2\sqrt{km}},\qquad \omega_n=\sqrt{k/m}\tag{9.20}
$$
$\zeta=0$: sin amortiguamiento; $\zeta=1$: amortiguamiento crítico; $\zeta>1$: sobreamortiguado. Un sistema físico pasivo siempre tiene $m,b,k>0$ y es estable. El control, como vamos a ver, cambia esos coeficientes: hay que verificar que sigan siendo positivos.

---

## 3. Control de un sistema de segundo orden (regulación)

Supongamos que podemos medir $x$ y $\dot x$ y proponemos una ley de control de **regulación** (mantener el bloque en $x=0$):
$$
f=-k_px-k_v\dot x\tag{9.35}
$$
Igualando con la dinámica a lazo abierto:
$$
m\ddot x+b\dot x+kx=-k_px-k_v\dot x\;\Rightarrow\;m\ddot x+(b+k_v)\dot x+(k+k_p)x=0\;\Rightarrow\;m\ddot x+b'\dot x+k'x=0\tag{9.36–9.38}
$$
con $b'=b+k_v$ y $k'=k+k_p$.

> [!tip] Qué hace el control
> $k_p$ actúa como un **resorte virtual** y $k_v$ como un **amortiguador virtual** que se suman a los físicos. Eligiendo las ganancias podemos hacer que el lazo cerrado se comporte como cualquier sistema de segundo orden: típicamente se elige una rigidez deseada $k'$ y amortiguamiento crítico $b'=2\sqrt{mk'}$. Si $b'$ o $k'$ fueran negativos, el sistema sería inestable (los errores se amplificarían).

> [!important] Esto es un control PD
> La ley (9.35) es un **PD (proporcional–derivativo)**, aunque Craig no siempre lo llame así. El objetivo es $x=0$, así que el error es $e=0-x=-x$ y la ley se puede escribir $f=k_pe+k_v\dot e$:
> - **P (proporcional)**, $k_pe$: empuja proporcional a lo lejos que estás del objetivo. Es el resorte virtual. Solo, lleva al objetivo pero se pasa y oscila.
> - **D (derivativo)**, $k_v\dot e$: reacciona a qué tan rápido cambia el error y frena. Es el amortiguador virtual. Solo, frena pero no lleva a ningún lado.
>
> Juntos llevan al objetivo sin oscilar. Se usan $x$ y $\dot x$ porque son lo que se mide, y porque una ley lineal en $x,\dot x$ sólo modifica los coeficientes de $\dot x$ y $x$ del sistema: el lazo cerrado sigue siendo de 2.º orden, pero con la rigidez y el amortiguamiento que elegimos. **El PD es la base de todos los controladores del segundo parcial**; de acá en adelante cambia lo que se le suma alrededor:
>
> | Dónde | Ley | Nombre |
> |---|---|---|
> | §3 (9.35) | $-k_px-k_v\dot x$ | PD |
> | §5 (9.50) | $\ddot x_d+k_v\dot e+k_pe$ | PD + feedforward de aceleración |
> | §6.2 (9.57) | $\dots+k_i\int e\,dt$ | PID |
> | [[T08 Control no lineal y cartesiano#2.2 Torque computado\|T08 §2.2]] (10.15) | $M(\ddot\Theta_d+K_v\dot E+K_pE)+V+G$ | PD + feedforward, con modelo completo |
> | [[T08 Control no lineal y cartesiano#3.3 ¿Cómo son los controles en la práctica?\|T08 §3.3]] (10.28) | PID $+\hat G(\Theta)$ | PID + gravedad (industria) |
> | [[T08 Control no lineal y cartesiano#4.2 Ejemplo 10.6 (Krasovski–LaSalle) — por qué funcionan los robots industriales\|T08 §4.2]] (10.45) | $K_pE-K_d\dot\Theta+G$ | PD + gravedad |
> | [[T09 Control de fuerza e híbrido#5.4 Esquema práctico (final)\|T09 §5.4]] (11.15) | $k_{pf}k_e^{-1}e_f-k_{vf}\dot x$ | PD sobre el error de fuerza |

> [!example] Ejemplo 9.4
> $m=1$, $b=1$, $k=1$; se quiere rigidez de lazo cerrado 16 y amortiguamiento crítico. Entonces $k'=16$, $b'=2\sqrt{16}=8$ ⇒ $k_p=15$, $k_v=7$. Notar que **las ganancias dependen de los parámetros** $m,b,k$.

---

## 4. Particionamiento de la ley de control

Esta es la idea más importante de todo el segundo parcial; se reutiliza en el control no lineal ([[T08 Control no lineal y cartesiano|T08]]) y en el de fuerza ([[T09 Control de fuerza e híbrido|T09]]). Dividimos el controlador en dos partes:
- una **parte basada en el modelo**, que usa el conocimiento de $m,b,k$ para que el sistema parezca una masa unitaria, y
- una **parte servo**, que es la realimentación con ganancias y que ahora no depende de los parámetros del sistema.

$$
f=\alpha f'+\beta\tag{9.41}
$$
$f'$ es una entrada ficticia: la nueva entrada del sistema "modificado". Reemplazando en la dinámica:
$$
m\ddot x+b\dot x+kx=\alpha f'+\beta\tag{9.42}
$$
Para que desde $f'$ el sistema sea una masa unitaria, elegimos
$$
\alpha=m,\qquad \beta=b\dot x+kx\qquad\Longrightarrow\qquad \ddot x=f'\tag{9.43, 9.44}
$$
¡El bloque desapareció! Sólo queda una masa de 1 kg sin resorte ni rozamiento. Ahora diseñamos el servo para esa masa unitaria, con el mismo **PD** de la sección 3:
$$
f'=-k_v\dot x-k_px\quad\Longrightarrow\quad \ddot x+k_v\dot x+k_px=0\tag{9.45, 9.46}
$$
$$
k_p=\omega_n^2\ (\text{rigidez de lazo cerrado}),\qquad k_v=2\sqrt{k_p}\ (\text{amortiguamiento crítico, independiente de } m,b,k)\tag{9.47}
$$

![[m06_fig12.png|560]]
*Figura 4: (Craig fig. 9.8) Sistema a lazo cerrado con control particionado. El bloque "basado en el modelo" cancela la dinámica propia y deja una masa unitaria; el servo tiene ganancias que no dependen de la planta.*

> [!example] Ejemplo 9.5 (mismo problema que 9.4, ahora particionado)
> $m=b=k=1$: $\alpha=1$, $\beta=\dot x+x$. Rigidez 16 y crítico: $k_p=16$, $k_v=2\sqrt{16}=8$. Las ganancias del servo son directamente las especificaciones.

---

## 5. Control de seguimiento de trayectorias

Ahora queremos que el bloque siga una trayectoria $x_d(t)$ (con $\dot x_d$, $\ddot x_d$ provistos por el generador de trayectorias). Definimos el error $e=x_d-x$; el servo es el mismo **PD** de antes, ahora sobre el error, más la aceleración deseada $\ddot x_d$ (**feedforward** de aceleración):
$$
f'=\ddot x_d+k_v\dot e+k_pe\tag{9.50}
$$
Como la parte basada en el modelo dejó $\ddot x=f'$:
$$
\ddot x=\ddot x_d+k_v\dot e+k_pe\quad\Rightarrow\quad \ddot e+k_v\dot e+k_pe=0\tag{9.51, 9.52}
$$

> [!important] Ecuación del error
> La dinámica del error es un sistema de segundo orden cuyos coeficientes **elegimos nosotros** ("ecuación en el espacio del error"). Si el modelo es perfecto, no hay ruido ni error inicial, el bloque sigue la trayectoria exactamente; si hay un error inicial, se extingue según (9.52) (por ejemplo, en forma críticamente amortiguada) y después se sigue la trayectoria. El término $\ddot x_d$ es clave: sin él, para acelerar el bloque haría falta que primero aparezca un error.

![[m06_fig13.png|560]]
*Figura 5: (Craig fig. 9.9) Controlador de seguimiento de trayectorias para el sistema masa–resorte.*

---

## 6. Rechazo de perturbaciones

Con una fuerza de perturbación $f_{dist}$ actuando sobre el bloque (rozamiento no modelado, un golpe, una carga), el análisis del lazo da
$$
\ddot e+k_v\dot e+k_pe=f_{dist}\tag{9.53}
$$
- Si $f_{dist}$ está acotada, $e(t)$ también lo está (estabilidad **BIBO**: entrada acotada, salida acotada).
- Error de estado estacionario ante perturbación **constante**: en reposo todas las derivadas son cero, entonces
$$
k_pe=f_{dist}\quad\Rightarrow\quad e=\frac{f_{dist}}{k_p}\tag{9.55, 9.56}
$$
Cuanto mayor $k_p$, menor el error, pero nunca es cero.

> [!warning] No está en Craig — masa no unitaria
> Craig escribe (9.53) pensando en la masa unitaria ($\alpha=1$). Si $\alpha=m\neq1$, la perturbación entra dividida por la masa: $\ddot e+k_v\dot e+k_pe=f_{dist}/m$ y $e_{ss}=f_{dist}/(m\,k_p)$. Es la versión escalar de lo que en [[T08 Control no lineal y cartesiano|T08]] aparece como $M^{-1}\tau_d$.

### 6.1 Cómo elegir (y justificar) las ganancias

Con la ley particionada, cada eje queda $\ddot e+k_v\dot e+k_pe=0$, que comparado con $s^2+2\zeta\omega_ns+\omega_n^2$ da
$$
k_p=\omega_n^2,\qquad k_v=2\zeta\omega_n\qquad(\zeta=1:\ k_v=2\sqrt{k_p})
$$
Entonces elegir ganancias es elegir **qué tan rápido** ($\omega_n$) y **con qué amortiguamiento** ($\zeta$) queremos que se extinga el error.
- $\zeta=1$ (crítico): la respuesta más rápida sin sobrepaso. Se justifica cuando pasarse es peligroso (chocar o penetrar una pared), que es el argumento usado en el [[TP Control explicado#5. Elección de ganancias|TP Control]]. Con $\zeta<1$ se gana velocidad a costa de oscilar.
- Tiempo de establecimiento (al 2 %) con amortiguamiento crítico: $(1+\omega_nt)e^{-\omega_nt}=0{,}02\Rightarrow t_s\approx5{,}8/\omega_n$. Ejemplo: si quiero que el error desaparezca en ≈ 1 s, $\omega_n\approx6$ rad/s, $k_p\approx36$, $k_v\approx12$.
- Qué mejora al subir $k_p$: respuesta más rápida, más rigidez frente a perturbaciones ($e_{ss}=f_{dist}/k_p$) y menos sensibilidad a errores de modelo.
- Qué limita a $k_p$: torques más grandes (saturación de los motores), excitación de resonancias no modeladas ($\omega_n\le\omega_{res}/2$, sección 7.3), ruido de los sensores amplificado, y el muestreo (hace falta $\omega_n\ll$ frecuencia de muestreo).

*(Esta subsección no está en Craig tal cual: $k_p=\omega_n^2$ y $k_v=2\sqrt{k_p}$ sí; el tiempo de establecimiento y la lista de criterios son de teoría de control general.)*

### 6.2 Acción integral

Para conseguir rechazo de perturbaciones constantes y además **error nulo** en estado estacionario:
$$
f'=\ddot x_d+k_v\dot e+k_pe+k_i\!\int\!e\,dt\quad\Rightarrow\quad \ddot e+k_v\dot e+k_pe+k_i\!\int\!e\,dt=f_{dist}\tag{9.57, 9.58}
$$
Derivando una vez para sacar la integral:
$$
\dddot e+k_v\ddot e+k_p\dot e+k_ie=\dot f_{dist}\tag{9.59}
$$
Si $f_{dist}$ es constante, $\dot f_{dist}=0$ y en estado estacionario $k_ie=0\Rightarrow e=0$ (9.60, 9.61). El sistema pasa a ser de **tercer orden**, $s^3+k_vs^2+k_ps+k_i=0$, que es estable sólo si $k_vk_p>k_i$ (criterio de Routh); usualmente $k_i$ se toma chico para que se parezca al de segundo orden. Es el clásico control **PID**. Es decir: el PD de siempre más una parte **I** (integral) que acumula el error mientras exista y empuja cada vez más fuerte hasta anularlo.

> [!warning] Errata en la diapositiva "Acción integral"
> La diapositiva escribe $f'=\ddot x_d+k_v\ddot e+k_pe+k_i\int e\,dt$. El término derivativo es $k_v\dot e$ (derivada primera del error), no $k_v\ddot e$.

> [!note]- Tiempo continuo vs. discreto (complemento)
> Todo lo anterior supone que la ley de control se calcula en tiempo cero. En realidad se calcula a una frecuencia de muestreo y la fuerza es una "escalera". La aproximación continua vale si el muestreo es mucho más rápido que la frecuencia natural del lazo (y al menos el doble de las resonancias estructurales que se quieran controlar).

---

## 7. Modelo simplificado de una articulación rotacional

Para aplicar todo esto a un robot real, modelamos una articulación: motor de CC, reductor y eslabón.

### 7.1 Ecuaciones del motor

El motor de CC genera un torque proporcional a la corriente de armadura y, al girar, actúa como generador (fuerza contraelectromotriz proporcional a la velocidad):
$$
\tau_m=k_mi_a\ (\text{constante de torque}),\qquad v=k_e\dot\theta_m\ (\text{constante de fcem})\tag{9.63, 9.64}
$$

![[m06_fig14.png|380]]
*Figura 6: (Craig fig. 9.11) Circuito de armadura de un motor de CC.*

El circuito de armadura (resistencia $r_a$, inductancia $l_a$, fuente $v_a$, fcem $k_e\dot\theta_m$) cumple
$$
l_a\dot i_a+r_ai_a=v_a-k_e\dot\theta_m\tag{9.65}
$$
En la práctica se usa un **amplificador de corriente**: un circuito que mide $i_a$ y ajusta $v_a$ para que circule la corriente deseada. Así se comanda torque directamente. La inductancia $l_a$ actúa como un filtro pasabajos entre la corriente pedida y el torque; si el lazo de control es mucho más lento que ese filtro, se puede despreciar $l_a$.

### 7.2 Ecuaciones con la reducción inercia efectiva

![[m06_fig15.png|460]]
*Figura 7: (Craig fig. 9.12) Modelo mecánico de un motor de CC conectado a través de un reductor (relación η) a una carga inercial. I_m, b_m: inercia y rozamiento del rotor; I, b: del eslabón.*

El reductor de relación $\eta>1$ multiplica el torque y divide la velocidad:
$$
\tau=\eta\,\tau_m,\qquad \dot\theta=\frac{1}{\eta}\dot\theta_m\tag{9.66}
$$
**Balance de torques en el rotor.** El torque del motor se gasta en acelerar su propio rotor, vencer su rozamiento, y empujar la carga. La carga necesita $I\ddot\theta+b\dot\theta$ del lado de salida, que visto desde el motor es eso dividido por $\eta$:
$$
\tau_m=I_m\ddot\theta_m+b_m\dot\theta_m+\frac1\eta\left(I\ddot\theta+b\dot\theta\right)\tag{9.67}
$$
Usando $\ddot\theta=\ddot\theta_m/\eta$, en variables del motor:
$$
\tau_m=\left(I_m+\frac{I}{\eta^2}\right)\ddot\theta_m+\left(b_m+\frac{b}{\eta^2}\right)\dot\theta_m\tag{9.68}
$$
y multiplicando por $\eta$ con $\ddot\theta_m=\eta\ddot\theta$, en variables de la carga:
$$
\tau=\left(I+\eta^2I_m\right)\ddot\theta+\left(b+\eta^2b_m\right)\dot\theta\tag{9.69}
$$
$I+\eta^2I_m$ es la **inercia efectiva** vista desde la salida y $b+\eta^2b_m$ el amortiguamiento efectivo.

> [!important] Por qué la reducción "linealiza" al robot
> Sabemos de dinámica que la inercia $I$ que ve una articulación cambia con la configuración y con la carga. Pero en la inercia efectiva aparece $\eta^2I_m$: con $\eta$ grande, el rotor del motor (cuya inercia es constante) pesa mucho y la variación de $I$ se vuelve un porcentaje chico del total. Por eso, en robots con mucha reducción, es razonable tratar la inercia efectiva como constante y cada articulación como un sistema lineal independiente. En un robot de accionamiento directo ($\eta=1$) esto no vale.

> [!example] Ejemplo 9.6
> Si la inercia aparente del vínculo $I$ varía entre 2 y 6 kg·m², la inercia del rotor es $I_m=0{,}01$ y la relación de engranajes es $\eta=30$, ¿cuáles son los valores mínimo y máximo de la inercia efectiva?
> $$I_{min}+\eta^2I_m=2{,}0+(900)(0{,}01)=11{,}0;\qquad I_{max}+\eta^2I_m=6{,}0+(900)(0{,}01)=15{,}0$$
> La inercia del eslabón varía un 200 % (2 → 6), pero la efectiva varía sólo un 36 % (11 → 15): como porcentaje del total, la variación se reduce mediante el engranaje.

Para que el lazo nunca quede subamortiguado, se diseña con la **inercia máxima** $I_{max}$: en las demás configuraciones queda crítico o sobreamortiguado.

> [!note]- Por qué diseñar con $I_{max}$ garantiza que no oscile
> Si diseño con $\alpha=I_{max}$ pero la inercia real es $I\le\alpha$, el lazo real queda con las ganancias multiplicadas por $\alpha/I\ge1$: $k_p'=\tfrac{\alpha}{I}k_p$, $k_v'=\tfrac{\alpha}{I}k_v$. El amortiguamiento real es $\zeta'=\dfrac{k_v'}{2\sqrt{k_p'}}=\zeta\sqrt{\alpha/I}\ge\zeta$. Con $\zeta=1$ de diseño, nunca baja de crítico.

### 7.3 Flexibilidades no modeladas

Engranajes, ejes, rodamientos y eslabones no son infinitamente rígidos: tienen **resonancias estructurales** que el modelo de segundo orden ignora. Para no excitarlas, una regla práctica es limitar la frecuencia natural de lazo cerrado a la mitad de la resonancia más baja:
$$
\omega_n\le\tfrac12\,\omega_{res}\tag{9.72}
$$
Esto pone un techo a las ganancias: subirlas mejora la respuesta y reduce el error, pero excitaría modos no modelados. Estimación de $\omega_{res}$: modelo masa–resorte equivalente, $\omega_{res}=\sqrt{k/m}$ (para una viga, la masa equivalente en la punta es ≈ $0{,}23\,m$; para un eje en torsión, ≈ $0{,}33\,I$). Robots industriales típicos: resonancias entre 5 y 25 Hz, es decir $\omega_{res}=2\pi f_{res}\approx$ 31–157 rad/s.

### 7.4 Resumen — control de una articulación

Hipótesis: (1) se desprecia $l_a$; (2) por la alta reducción, la inercia efectiva se toma constante e igual a $I_{max}+\eta^2I_m$; (3) se desprecian las flexibilidades, salvo la resonancia más baja, que limita las ganancias. Con el controlador particionado:

> [!abstract] Control de una articulación (Craig 9.78–9.81)
> $$\alpha=I_{max}+\eta^2I_m,\qquad \beta=(b+\eta^2b_m)\dot\theta,\qquad \tau'=\ddot\theta_d+k_v\dot e+k_pe$$
> $$\text{lazo cerrado: }\ \ddot e+k_v\dot e+k_pe=\tau_{dist}/\alpha,\qquad k_p=\omega_n^2=\tfrac14\omega_{res}^2,\qquad k_v=2\sqrt{k_p}=\omega_{res}$$
> ($\beta$ no tiene término de resorte porque una articulación no tiene resorte; $\tau'$ es el **PD + feedforward** de la sección 5.)

---

## 8. Control en espacio de robot y arquitectura industrial

Volviendo al robot completo (figura 1): el torque de lazo abierto "ideal" sería
$$
\tau=M(\Theta_d)\ddot\Theta_d+V(\Theta_d,\dot\Theta_d)+G(\Theta_d),\qquad\text{con errores } E=\Theta_d-\Theta,\ \dot E=\dot\Theta_d-\dot\Theta.
$$
En el control lineal se cierra un lazo PD/PID **por articulación**, tratando el acoplamiento entre articulaciones como una perturbación (por ejemplo, el PUMA 560 de [[T02 Cinemática directa y DH#8. Ejemplo industrial el PUMA 560|T02 §8]] tiene un microprocesador por articulación corriendo un PID a ≈ 1 kHz).

La limitación es evidente: las ganancias fijas no pueden dar amortiguamiento crítico en todo el espacio de trabajo, porque la inercia y los acoplamientos cambian con la configuración. [[T08 Control no lineal y cartesiano|T08]] resuelve esto usando el modelo dinámico completo dentro del lazo.

---

## 9. Ejercicio resuelto

> [!example] Enunciado A
> Planta con $m=2$ kg, $b=1$ N·s/m, $k=1$ N/m. Diseñar un control particionado con rigidez de lazo cerrado 16 y amortiguamiento crítico. ¿Cuánto tarda en establecerse? ¿Qué error deja una perturbación constante de 4 N?
>
> 1. **Parte del modelo**: $\alpha=m=2$, $\beta=b\dot x+kx=\dot x+x$ → la planta se ve como masa unitaria.
> 2. **Servo**: rigidez 16 → $k_p=16$ → $\omega_n=4$ rad/s; crítico → $k_v=2\sqrt{16}=8$.
> 3. **Ley completa**: $f=2(\ddot x_d+8\dot e+16e)+\dot x+x$.
> 4. **Establecimiento** (2 %): $t_s\approx5{,}8/4=1{,}45$ s.
> 5. **Perturbación de 4 N** (masa no unitaria): $e=\dfrac{f_{dist}}{m\,k_p}=\dfrac{4}{2\cdot16}=0{,}125$ m. Con un PID ese error se va a cero.

> [!example] Enunciado B
> Articulación con $I\in[2,6]$ kg·m², motor con $I_m=0{,}01$ kg·m², reductor $\eta=30$, primera resonancia a 8 Hz. Elegir $\alpha$, $k_p$ y $k_v$.
>
> 1. Inercia reflejada del motor: $\eta^2I_m=900\cdot0{,}01=9$. Efectiva: entre 11 y 15 (ejemplo 9.6).
> 2. $\alpha=I_{max}+\eta^2I_m=15$ (diseño con la mayor).
> 3. $\omega_{res}=2\pi\cdot8=50{,}3$ rad/s → $\omega_n=\omega_{res}/2=25{,}1$ rad/s.
> 4. $k_p=\omega_{res}^2/4=632$, $k_v=\omega_{res}=50{,}3$ (crítico: $2\sqrt{632}=50{,}3$ ✔).
> 5. Con la inercia mínima (11), el amortiguamiento real es $\sqrt{15/11}=1{,}17$: sobreamortiguado, nunca se pasa.

> [!example]- Preguntas de examen típicas
> 1. Diseñar $\alpha,\beta,k_p,k_v$ para un masa–resorte con rigidez y amortiguamiento pedidos.
> 2. Error estacionario ante perturbación constante, con y sin integral.
> 3. Inercia efectiva con reductor; por qué se diseña con $I_{max}$.
> 4. ¿Qué limita las ganancias?
