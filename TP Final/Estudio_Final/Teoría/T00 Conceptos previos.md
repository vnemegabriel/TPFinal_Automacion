---
tags: [automacion, teoria, base]
---
# T00 · Conceptos previos (lo que la materia da por sabido)

> [!abstract] Para qué está esta nota
> La materia usa álgebra lineal, mecánica y control como si ya los supieras. Si nunca cursaste Automación Industrial (o hace mucho que no ves esto), **leé esta nota primero**. Cada sección es corta y está pensada para entender las otras notas, no para ser un curso completo. Al final hay un **glosario** de todos los términos de robótica.

↑ [[00 Índice Automación Industrial|Índice]] · → [[T01 Descripciones espaciales]]

---

## 1. Vectores
Un **vector** es una flecha: tiene dirección y largo. En 3D se escribe con 3 números (sus **componentes**) $v=(v_x,v_y,v_z)$. Un **versor** es un vector de largo 1 (sirve para indicar *solo* una dirección); se marca con sombrero: $\hat X$.

### Producto escalar (da un número)
$$a\cdot b=a_xb_x+a_yb_y+a_zb_z=|a||b|\cos\varphi$$
- Mide **cuánto apunta uno en la dirección del otro**. Si son perpendiculares, da 0.
- Si $\hat u$ es un versor, $a\cdot\hat u$ es la **proyección** de $a$ sobre esa dirección (su "componente" en esa dirección).

### Producto vectorial (da otro vector)
$$a\times b=(a_yb_z-a_zb_y,\;a_zb_x-a_xb_z,\;a_xb_y-a_yb_x)$$
- Es **perpendicular** a $a$ y a $b$; su sentido sale de la **regla de la mano derecha** (dedos de $a$ hacia $b$, el pulgar marca $a\times b$).
- Largo $=|a||b|\sin\varphi$. Si son paralelos, da 0.
- Aparece todo el tiempo en mecánica: **velocidad de un punto que gira** $v=\omega\times r$ y **momento de una fuerza** $N=r\times F$.

## 2. Matrices
- Una matriz $A$ multiplicada por un vector $x$ da otro vector: $Ax$. Una buena forma de verlo: **$Ax$ es una combinación de las columnas de $A$**, con pesos $x_1,x_2,\dots$
- **Traspuesta** $A^T$: filas ↔ columnas. $(AB)^T=B^TA^T$.
- **Inversa** $A^{-1}$: deshace lo que hace $A$ ($A^{-1}A=I$). Solo existe si $\det A\neq0$.
- **Determinante**: cuánto "estira" la matriz áreas o volúmenes. $\det A=0$ significa que **aplasta** el espacio a una dimensión menor (pierde una dirección): no se puede invertir. Esta idea es exactamente la de **singularidad** del robot ([[T04 Jacobiano velocidades y fuerzas#4. Singularidades|T04]]).
- **Rango**: cuántas direcciones independientes "sobreviven" (cuántas columnas independientes tiene).
- **Diagonal**: solo números en la diagonal; cada componente se trata por separado (desacoplado).
- **Simétrica**: $A=A^T$.
- **Definida positiva**: $x^TAx>0$ para todo $x\neq0$. Intuición: $\tfrac12x^TAx$ es como una **energía** que siempre es positiva. La matriz de masas del robot es así ([[T05 Dinámica]]).
- **Autovalores y autovectores**: $Av=\lambda v$. Hay direcciones especiales $v$ que la matriz **no gira**, solo las estira por $\lambda$. Se calculan con $\det(A-\lambda I)=0$.
- **Valores singulares**: generalizan "cuánto estira" una matriz en cada dirección. El más chico ($\sigma_{min}$) dice cuán cerca está de aplastar alguna dirección.

## 3. Trigonometría que se usa siempre
- Notación de la materia: $c_1=\cos\theta_1$, $s_1=\sin\theta_1$, $c_{12}=\cos(\theta_1+\theta_2)$.
- Suma de ángulos: $\cos(a+b)=\cos a\cos b-\sin a\sin b$, $\sin(a+b)=\sin a\cos b+\cos a\sin b$.
- $\cos^2+\sin^2=1$.
- **Ley de los cosenos**: en un triángulo de lados $a,b,c$ con ángulo $\gamma$ opuesto a $c$: $c^2=a^2+b^2-2ab\cos\gamma$.
- **atan2(y, x)**: el ángulo del punto $(x,y)$ medido desde el eje $x$, **en el cuadrante correcto** (entre −180° y 180°). $\arctan(y/x)$ no distingue $(1,1)$ de $(-1,-1)$; atan2 sí. En robótica siempre se usa atan2.

## 4. Derivadas
- **Punto arriba** = derivada respecto del tiempo: $\dot\theta=d\theta/dt$ (velocidad), $\ddot\theta$ (aceleración).
- **Regla de la cadena**: $\frac{d}{dt}\cos\theta=-\sin\theta\,\dot\theta$.
- **Derivada parcial** $\partial f/\partial x$: cuánto cambia $f$ si muevo solo $x$.
- **Jacobiano (en general)**: si $y=f(x)$ con varias entradas y salidas, $J_{ij}=\partial y_i/\partial x_j$. Para cambios chicos: $\Delta y\approx J\,\Delta x$. Es "la derivada" de una función de varias variables. En robótica, $f$ es la cinemática directa ([[T04 Jacobiano velocidades y fuerzas]]).

## 5. Mecánica básica
- **Newton**: $F=ma$ (para un cuerpo, la aceleración de su **centro de masa**).
- **Torque o momento** $\tau$: la "fuerza de giro". Una fuerza $F$ a distancia $r$ de un eje produce $\tau=r\times F$ (módulo $rF\sin\varphi$).
- **Momento de inercia** $I$: la "masa" para girar. Depende de cómo está repartida la masa respecto del eje ($I=\sum mr^2$): una barra cuesta más girarla desde la punta que desde el centro.
- Equivalente de Newton para giros: $\tau=I\dot\omega$.
- **Energía cinética** $\tfrac12mv^2+\tfrac12I\omega^2$; **potencial gravitatoria** $mgh$.
- **Potencia** = fuerza × velocidad = torque × velocidad angular. **Trabajo** = potencia acumulada.
- **Velocidad angular** $\omega$: vector a lo largo del eje de giro, módulo = qué tan rápido gira (rad/s).
- **Fuerzas "ficticias"** que aparecen cuando algo gira: **centrífuga** (empuja hacia afuera del eje, crece con $\omega^2$) y **Coriolis** (aparece si además te movés radialmente; es lo que siente un patinador cuando cierra los brazos y acelera el giro).

## 6. Ecuaciones diferenciales de segundo orden (la base de todo el control)
El modelo más importante de la materia es la **masa–resorte–amortiguador**:
$$m\ddot x+b\dot x+kx=f$$
masa $m$, amortiguador $b$ (frena proporcional a la velocidad), resorte $k$ (tira proporcional a la posición), fuerza aplicada $f$.

**Cómo se resuelve** (sin fuerza, $f=0$):
1. Propongo $x=e^{st}$ (una exponencial).
2. Reemplazo: $ms^2+bs+k=0$ → **ecuación característica**.
3. Sus raíces $s_1,s_2$ se llaman **polos**. Dicen cómo se mueve el sistema:
   - Reales negativos → decae sin oscilar.
   - Complejos con parte real negativa → oscila y decae.
   - Parte real positiva → **crece: inestable**.
4. Forma estándar: $s^2+2\zeta\omega_ns+\omega_n^2$, con $\omega_n$ = **frecuencia natural** (qué tan rápido responde) y $\zeta$ = **amortiguamiento** ($\zeta=1$: **crítico**, lo más rápido sin pasarse).

> [!tip] Lo que hay que llevarse
> **Elegir un controlador = elegir los coeficientes de esta ecuación** (es decir, dónde caen los polos). Todo [[T07 Control lineal]] es eso.

## 7. Control vocabulario y diagramas de bloques
- **Planta**: el sistema que quiero controlar (el robot).
- **Referencia / consigna / deseado** ($x_d$): lo que quiero que haga.
- **Error**: $e=x_d-x$ (deseado − medido).
- **Lazo abierto**: calculo la orden sin mirar qué pasó. **Lazo cerrado (realimentación)**: mido, comparo con lo deseado y corrijo según el error.
- **Ganancia**: el número por el que multiplico el error.
- **Control P, PD, PID**: la orden es proporcional al error (P), más a su derivada (D: frena si el error cambia rápido), más a su integral (I: elimina errores que quedan "estacionados").
- **Feedforward (prealimentación)**: agregar a la orden lo que **ya sé** que va a hacer falta (por ejemplo, la aceleración deseada), sin esperar a que aparezca un error.
- **SISO / MIMO**: una entrada y una salida / varias entradas y salidas.
- **Saturación**: el motor tiene un máximo; pedirle más no sirve.
- **Estado**: el conjunto mínimo de variables que describen el sistema en un instante (para un robot: posiciones y velocidades articulares). **Espacio de estados**: escribir el modelo como $\dot x=f(x,u)$.

### Cómo leer un diagrama de bloques
- Las **flechas** son señales (números que viajan).
- Un **rectángulo** multiplica (o procesa) la señal que entra.
- Un **círculo con Σ** suma; los signos junto a cada flecha dicen si suma o resta. El primer Σ casi siempre calcula el error (deseado − medido).
- Una flecha que vuelve hacia atrás = **realimentación**.
- Línea punteada = la señal se usa para **ajustar** un bloque (no entra a sumar).

## 8. Herramientas de software
- **MATLAB / Simulink**: cálculo numérico y simulación con bloques.
- **Robotics Toolbox (Peter Corke)**: librería de MATLAB (y Python) para robots. Las funciones que aparecen en los TPs:

| Función | Qué hace | Teoría |
|---|---|---|
| `Link`, `SerialLink` | definir el robot con su tabla DH | [[T02 Cinemática directa y DH]] |
| `fkine(q)` | cinemática directa | [[T02 Cinemática directa y DH]] |
| `ikine(T)` | cinemática inversa numérica | [[T03 Cinemática inversa]] |
| `jacob0(q)` | Jacobiano en la base | [[T04 Jacobiano velocidades y fuerzas]] |
| `rne(q,qd,qdd)` | torques necesarios (Newton–Euler) | [[T05 Dinámica]] |
| `accel(q,qd,tau)` | aceleración que producen unos torques (simular) | [[T05 Dinámica]] |
| `jtraj`, `ctraj` | trayectorias articular y cartesiana | [[T06 Trayectorias]] |
| `perturb(p)` | copia del robot con masas cambiadas al azar | [[T08 Control no lineal y cartesiano]] |
- **URDF**: archivo estándar (XML) con la geometría, masas e inercias de un robot, que publican los fabricantes.

---

## 9. Glosario de robótica
| Término | Qué significa |
|---|---|
| **Manipulador** | Brazo robótico: cadena de cuerpos rígidos unidos por articulaciones. |
| **Eslabón (link)** | Cada cuerpo rígido del brazo. |
| **Articulación (joint)** | Unión entre eslabones. **R** = rotacional (gira, variable $\theta$); **P** = prismática (desliza, variable $d$). |
| **GDL** | Grados de libertad: cuántos números independientes hacen falta para describir la posición del robot (en un brazo serie, el número de articulaciones). Para ubicar y orientar algo en el espacio hacen falta 6. |
| **Terna (trama, frame)** | Sistema de 3 ejes perpendiculares $\hat X,\hat Y,\hat Z$ con un origen, "pegado" a un cuerpo. Se escribe $\{A\}$. |
| **Pose** | Posición + orientación de un cuerpo. |
| **Configuración** | El vector de variables articulares $q=(\theta_1,\dots,\theta_n)$. |
| **Efector final / herramienta / TCP** | Lo que está en la punta (pinza, ventosa). TCP = *tool center point*, el punto de trabajo de la herramienta. |
| **Muñeca** | Las últimas articulaciones, que orientan la herramienta. **Muñeca esférica**: sus 3 ejes se cortan en un punto. |
| **Espacio articular** | Describir todo con los ángulos de las articulaciones. |
| **Espacio cartesiano** | Describir todo con $x,y,z$ y orientación de la herramienta. |
| **Cinemática directa / inversa** | Ángulos → pose de la herramienta / pose → ángulos. En inglés *forward / inverse kinematics*; por eso a veces aparece **IK** = cinemática inversa. |
| **Espacio de trabajo** | Todos los puntos a los que llega la herramienta. |
| **Singularidad** | Configuración donde el robot pierde (al menos) una dirección de movimiento. |
| **Trayectoria** | Camino + cuándo se pasa por cada punto. |
| **Punto vía** | Punto intermedio por donde tiene que pasar una trayectoria. |
| **Dinámica** | Relación entre torques de los motores y movimiento. |
| **Torque computado (par calculado)** | Control que usa el modelo dinámico para cancelar inercias, gravedad y acoplamientos. |
| **Control híbrido** | Controlar posición en algunas direcciones y fuerza en otras. |
| **Compliancia** | Lo contrario de rigidez: cuánto cede algo al empujarlo. |
