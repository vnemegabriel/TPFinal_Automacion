---
tags: [automacion, teoria, segundo-parcial]
fuente: "Apéndice A1 (Ghersin, Åström–Murray cap. 5) · Marco teórico 2do parcial, Parte V"
---
# T10 · Estabilidad en espacio de estados
*Basado en el apéndice A1 de clase ("Introducción a sistemas de control", A. S. Ghersin), que sigue a Åström & Murray, Feedback Systems, cap. 5.*

← [[T09 Control de fuerza e híbrido]] · ↑ [[00 Índice Automación Industrial|Índice]]

> [!note] No está en Craig (salvo la idea de Lyapunov y LaSalle)
> Toda esta parte viene del apéndice A1. En Craig sólo aparece el método de Lyapunov aplicado ([[T08 Control no lineal y cartesiano#4. Análisis de estabilidad de Lyapunov aplicado|T08 §4]]). En el cronograma, Lyapunov se da en la clase 19 junto con control no lineal; esta nota lo profundiza.

Esta parte da las herramientas para responder **"¿el lazo cerrado es estable?"**. *Si no querés meterte a fondo, leé directamente el [[#9. Lo más importante (resumen para no meterse de más)|resumen de la sección 9]].* Primero, sistemas lineales $\dot x=Ax$ (todo se reduce a los autovalores de $A$); después, fenómenos que sólo aparecen en sistemas no lineales; y por último el método de Lyapunov, que sirve para ambos.

> [!note]- Repaso: estado y autovalores
> - **Estado**: el conjunto mínimo de variables que describen el sistema en un instante (en un robot, posiciones y velocidades articulares; en una masa–resorte, $x$ y $\dot x$). Escribir el modelo como $\dot x=F(x)$, con $x$ el vector de estado, es usar **espacio de estados**. Por ejemplo, $m\ddot x+b\dot x+kx=0$ con $x_1=x$, $x_2=\dot x$ queda $\dot x_1=x_2$, $\dot x_2=-\tfrac kmx_1-\tfrac bmx_2$.
> - **Autovalores** de $A$: los números $\lambda$ con $Av=\lambda v$ para algún $v\neq0$ (autovector). Se calculan con $\det(\lambda I-A)=0$. Para un sistema de 2.º orden escrito en estados, los autovalores de $A$ son exactamente los **polos** de [[T07 Control lineal#2. El sistema de segundo orden|T07 §2]].

---

## 1. Estabilidad de sistemas lineales

### 1.1 Caso diagonalizable

Sistema autónomo $\dot x=Ax$, con solución $x(t)=e^{At}x(0)$, donde $e^{At}=I+At+\tfrac1{2!}(At)^2+\cdots$. Si $A$ es diagonalizable, hacemos un cambio de coordenadas $z=Tx$ que la diagonaliza:
$$
\dot z=T\dot x=TAx=(TAT^{-1})z=\Lambda z,\qquad \Lambda=\begin{bmatrix}\lambda_1&&0\\&\ddots&\\0&&\lambda_n\end{bmatrix}
$$
Las potencias de una matriz diagonal son triviales, $(\Lambda t)^k=\mathrm{diag}\left((\lambda_1t)^k,\dots,(\lambda_nt)^k\right)$, así que sumando la serie:
$$
e^{\Lambda t}=\begin{bmatrix}e^{\lambda_1t}&&0\\&\ddots&\\0&&e^{\lambda_nt}\end{bmatrix}
$$
En coordenadas $z$ cada componente evoluciona sola: $z_i(t)=e^{\lambda_it}z_i(0)$. Y $x=T^{-1}z$ es una combinación de esas exponenciales.

> [!tip] Autovectores = modos
> Si $Av=\lambda v$, entonces
> $$e^{At}v=\left(I+At+\tfrac12A^2t^2+\cdots\right)v=v+\lambda tv+\tfrac{\lambda^2t^2}{2}v+\cdots=e^{\lambda t}v.$$
> Es decir, si el estado arranca sobre un autovector, se queda sobre esa recta y sólo cambia de tamaño como $e^{\lambda t}$. Cada autovector es un **modo**. Un autovalor con $|\lambda|$ grande es un modo **rápido**; con $|\lambda|$ chico, un modo **lento**. En el retrato de fase, las trayectorias primero "caen" rápido sobre la dirección lenta y después se deslizan lentamente por ella hacia el origen.

![[m06_fig29.png|700]]
*Figura 1: Retratos de fase de un sistema lineal con modos lento y rápido (rectas rojas: autovectores). Al iniciar sobre cada autovector, el estado decae con su propio $\lambda$.*

### 1.2 Caso general — forma de Jordan

**Teorema (descomposición de Jordan).** Toda matriz $A\in\mathbb R^{n\times n}$ puede transformarse a la forma de Jordan, con los autovalores de $A$ determinando los $\lambda_i$:
$$
\dot z=(TAT^{-1})z=Jz,\qquad J=\begin{bmatrix}J_1&&0\\&\ddots&\\0&&J_k\end{bmatrix},\qquad J_i=\begin{bmatrix}\lambda_i&1&&0\\&\lambda_i&\ddots&\\&&\ddots&1\\0&&&\lambda_i\end{bmatrix}
$$
Cada $J_i$ es un **bloque de Jordan** (aparece cuando un autovalor repetido no tiene suficientes autovectores). Como $J$ es diagonal por bloques, $e^{Jt}=\mathrm{diag}(e^{J_1t},\dots,e^{J_kt})$.

> [!note]- Detalle: cálculo de $e^{J_it}$ (bloque de Jordan y matriz nilpotente)
> Escribimos $J_i=\lambda_iI+N$, donde $N$ tiene unos en la superdiagonal. Las potencias de $N$ se calculan fácil: la diagonal de unos se va corriendo hacia arriba hasta desaparecer. Por ejemplo, para $n=3$:
> $$N=\begin{bmatrix}0&1&0\\0&0&1\\0&0&0\end{bmatrix},\qquad N^2=\begin{bmatrix}0&0&1\\0&0&0\\0&0&0\end{bmatrix},\qquad N^3=0.$$
> Se dice que $N$ es **nilpotente** de orden $n$: $N^n=0$. Como $\lambda_iI$ conmuta con $N$:
> $$e^{J_it}=e^{(\lambda_iI+N)t}=e^{\lambda_it}e^{Nt},\qquad e^{Nt}=I+Nt+\tfrac1{2!}N^2t^2+\cdots+\tfrac{1}{(n_i-1)!}N^{n_i-1}t^{n_i-1}$$
> (la serie es finita), y por lo tanto
> $$e^{J_it}=\begin{bmatrix}1&t&\frac{t^2}{2!}&\cdots&\frac{t^{n-1}}{(n-1)!}\\&1&t&\cdots&\frac{t^{n-2}}{(n-2)!}\\&&\ddots&\ddots&\vdots\\&&&1&t\\0&&&&1\end{bmatrix}e^{\lambda_it}.$$

Aparecen términos $t^ke^{\lambda_it}$. Si $\mathrm{Re}\,\lambda_i<0$ igual tienden a cero (la exponencial le gana a cualquier polinomio, como $(c_1+c_2t)e^{-at}\to0$ en el caso críticamente amortiguado de [[T07 Control lineal|T07]]).

> [!example] Ejemplo: un bloque de Jordan 2×2
> $A=\begin{bmatrix}-1&1\\0&-1\end{bmatrix}$ tiene $\lambda=-1$ doble y un solo autovector. Resolviendo de abajo hacia arriba: $x_2=c_2e^{-t}$, y $\dot x_1=-x_1+c_2e^{-t}$ da $x_1=(c_1+c_2t)e^{-t}$. Aparece el $t\,e^{-t}$, que igual tiende a 0.

> [!important] Teorema 5.1 (estabilidad de un sistema lineal)
> El sistema $\dfrac{dx}{dt}=Ax$ es **asintóticamente estable si y sólo si todos los autovalores de $A$ tienen parte real estrictamente negativa**, y es inestable si algún autovalor tiene parte real estrictamente positiva.

(Si hay autovalores con parte real nula, depende: con bloques de Jordan de tamaño 1 es estable no asintótico; con bloques mayores aparecen términos $t^k$ que crecen.)

### 1.3 Solución forzada

Para $\dfrac{dx}{dt}=Ax+Bu$ ($u$ = entrada, por ejemplo el torque; $B$ = matriz que dice cómo entra, nada que ver con la $B$ de Coriolis de T05) la solución es la de la homogénea más una convolución con la entrada:
$$
x(t)=e^{At}x(0)+\int_0^te^{A(t-\tau)}Bu(\tau)\,d\tau
$$

> [!note]- Verificación (complemento)
> Con la regla de Leibniz:
> $$\frac{d}{dt}\int_{f(t)}^{g(t)}H(t,\tau)\,d\tau=H(t,g(t))\,\dot g(t)-H(t,f(t))\,\dot f(t)+\int_{f(t)}^{g(t)}\frac{\partial}{\partial t}H(t,\tau)\,d\tau.$$
> Con $H(t,\tau)=e^{A(t-\tau)}Bu(\tau)$, $g(t)=t$, $f(t)=0$: el primer término da $e^{A\cdot0}Bu(t)=Bu(t)$, el segundo es cero y el tercero $\int_0^tAe^{A(t-\tau)}Bu(\tau)\,d\tau$. Entonces
> $$\frac{dx}{dt}=Ae^{At}x(0)+\int_0^tAe^{A(t-\tau)}Bu(\tau)\,d\tau+Bu(t)=Ax(t)+Bu(t)\ \checkmark$$

---

## 2. Fenómenos no lineales

En sistemas no lineales $\dot x=F(x)$ pueden pasar cosas imposibles en los lineales.

**Tiempo de escape finito.** Sea $x\in\mathbb R$ y $\dfrac{dx}{dt}=x^2$, $x(0)=1$. La función $x(t)=\dfrac1{1-t}$ cumple la ecuación ($\dot x=\frac{1}{(1-t)^2}=x^2$) y la condición inicial. La solución tiende a infinito cuando $t\to1$: el sistema tiene **tiempo de escape finito**; la solución sólo existe en $0\le t<1$.

**Solución no única.** $\dfrac{dx}{dt}=2\sqrt x$, $x(0)=0$. Para cualquier $a\ge0$,
$$
x(t)=\begin{cases}0 & 0\le t\le a\\ (t-a)^2 & t>a\end{cases}\qquad\qquad \frac{dx}{dt}=\begin{cases}0 & 0\le t\le a\\ 2(t-a) & t>a\end{cases}
$$
es solución (verificar: $2\sqrt{(t-a)^2}=2(t-a)$). Hay **infinitas soluciones** con la misma condición inicial: el sistema puede "decidir" cuándo arrancar.

![[m06_fig30.png|620]]
*Figura 2: Izquierda: tiempo de escape finito. Derecha: soluciones no únicas (una por cada $a$).*

**Existencia y unicidad: Lipschitz.** Puede haber dificultades aun con ecuaciones simples. La existencia y unicidad se garantizan pidiendo **continuidad Lipschitz**: existe $c\in\mathbb R$ tal que
$$
\|F(x)-F(y)\|<c\,\|x-y\|\qquad\forall x,y.
$$
Una condición suficiente es que el Jacobiano $\partial F/\partial x$ esté uniformemente acotado. En el primer ejemplo, $\partial F/\partial x=2x$ crece sin cota para $x$ grande (por eso escapa); en el segundo, $\partial F/\partial x=1/\sqrt x$ es infinito en el origen (por eso no hay unicidad).

---

## 3. Campo vectorial y retrato de fase

Para $\dfrac{dx}{dt}=F(x)$ con $x\in\mathbb R^2$, en cada punto del plano dibujamos la flecha $F(x)$: es el **campo vectorial**. Las soluciones son curvas siempre tangentes a esas flechas; dibujar muchas da el **retrato de fase**. Permite ver la dinámica entera de un vistazo, sin resolver nada.

![[m06_fig31.png|560]]
*Figura 3: (a) Campo vectorial y (b) retrato de fase de un sistema con un foco estable en el origen.*

### 3.1 Ejemplo — péndulo invertido

Péndulo invertido (por ejemplo, un cohete en la plataforma o un péndulo sobre un carro con entrada $u$, la aceleración de la base), con $x_1=\theta$ medido **desde la vertical superior** y $x_2=\dot\theta$. Normalizando ($mgl/J_t=1$, $l/J_t=1$) y con rozamiento $c$:
$$
\frac{dx}{dt}=\begin{bmatrix}x_2\\ \sin x_1-cx_2+u\cos x_1\end{bmatrix},\qquad\text{equilibrios con }u=0:\quad x_e=\begin{bmatrix}\pm n\pi\\0\end{bmatrix}.
$$

![[m06_fig32.png|560]]
*Figura 4: Retrato de fase del péndulo invertido sin control ($u=0$, $c=0{,}1$). Los equilibrios en $0,\pm2\pi$ (arriba) son inestables (sillas); los de $\pm\pi$ (colgando) son estables: las trayectorias espiralan hacia ellos.*

### 3.2 Linealización, transferencia y control del péndulo

**Linealizar** es reemplazar $F(x)$ cerca del equilibrio por su aproximación lineal: $A=\partial F/\partial x$ (el Jacobiano, como en [[T04 Jacobiano velocidades y fuerzas|T04]]) evaluado en el equilibrio. Con $u$ aplicada directamente ($\dot x_2=\sin x_1+u$), alrededor del equilibrio inestable $x=0$ usamos $\sin x_1\approx x_1$:
$$
\begin{bmatrix}\dot x_1\\\dot x_2\end{bmatrix}=\begin{bmatrix}x_2\\ \sin x_1+u\end{bmatrix}\approx\begin{bmatrix}x_2\\x_1+u\end{bmatrix}=\begin{bmatrix}0&1\\1&0\end{bmatrix}x+\begin{bmatrix}0\\1\end{bmatrix}u.
$$
Autovalores: $\det(\lambda I-A)=\lambda^2-1\Rightarrow\lambda_1=1$, $\lambda_2=-1$. Uno es positivo: **inestable a lazo abierto**. Tomando $y=x_1=[1\ 0]\,x$, la transferencia es
$$
G(s)=C(sI-A)^{-1}B=\frac{1}{s^2-1}=\frac{1}{(s+1)(s-1)}.
$$
**Realimentación de estados.** $u=-k_1x_1-k_2x_2=-[k_1\ k_2]\,x$:
$$
\dot x=\begin{bmatrix}0&1\\1&0\end{bmatrix}x-\begin{bmatrix}0\\1\end{bmatrix}[k_1\ k_2]\,x=\begin{bmatrix}0&1\\1-k_1&-k_2\end{bmatrix}x.
$$
Polinomio característico de lazo cerrado: $\lambda(s)=s^2+k_2s+(k_1-1)$. Eligiendo $k_1=101$, $k_2=20$:
$$
\lambda(s)=s^2+20s+100=(s+10)^2\quad\Rightarrow\quad\lambda_{1,2}=-10.
$$
A lazo cerrado, polo doble en $-10$: críticamente amortiguado y estable. Como $x_1=\theta$ y $x_2=\dot\theta$, esta realimentación de estados **es un PD**: $k_1$ es la parte P y $k_2$ la parte D. (Igual que en [[T07 Control lineal#3. Control de un sistema de segundo orden (regulación)|T07 §3]]: $k_1-1$ hace de rigidez y $k_2$ de amortiguamiento.)

![[m06_fig33.png|650]]
*Figura 5: Simulación con control (planta no lineal, $\theta(0)=30°$): el ángulo vuelve a la vertical sin oscilar en menos de 1 s.*

![[m06_fig34.png|650]]
*Figura 6: Simulación sin control (desde $\theta(0)=2°$, con rozamiento): el péndulo cae, oscila alrededor de 180° (colgando) y se asienta ahí. En el plano de fase, la espiral converge al equilibrio estable (180°, 0).*

---

## 4. Definiciones de estabilidad

**Estabilidad (en el sentido de Lyapunov).** Sea $x(t;a)$ la solución con condición inicial $a$. La solución es **estable** si otras soluciones que arrancan cerca de $a$ se mantienen cerca de $x(t;a)$. Formalmente: para todo $\epsilon>0$ existe $\delta>0$ tal que
$$
\|b-a\|<\delta\;\Longrightarrow\;\|x(t;b)-x(t;a)\|<\epsilon\quad\forall\,t>0.
$$

> [!tip] Cómo leer la definición
> Es un desafío: "vos me das un tubo de radio $\epsilon$ alrededor de la solución (tan finito como quieras), y yo te encuentro un radio $\delta$ de condiciones iniciales tal que todo lo que arranque ahí nunca sale del tubo". No pide que las soluciones se acerquen, sólo que no se alejen. Si $\epsilon$ es muy chico, puede hacer falta $\delta\ll\epsilon$. Si es estable pero las trayectorias no convergen, se dice **neutralmente estable**.

![[m06_fig35.png|520]]
*Figura 7: (Åström–Murray fig. 5.6) Concepto de Lyapunov: todas las soluciones que arrancan suficientemente cerca permanecen dentro de un tubo de diámetro $\epsilon$.*

**Caso particular: punto de equilibrio** $x(t;a)=x_e$. La condición queda
$$
\|x(0)-x_e\|<\delta\;\Longrightarrow\;\|x(t)-x_e\|<\epsilon\quad\forall\,t>0,\tag{5.7}
$$
y decimos simplemente que el punto de equilibrio es estable. Ejemplo: $\dot x_1=x_2$, $\dot x_2=-x_1$ (oscilador sin rozamiento): las trayectorias son círculos. Si arrancamos dentro del círculo de radio $\delta$, nos quedamos dentro del de radio $\epsilon$; ojo, no necesariamente dentro de cada círculo individual, por eso hay que elegir $\delta<\epsilon$.

**Estabilidad asintótica.** La solución es **asintóticamente estable** si es estable en el sentido de Lyapunov y además las soluciones cercanas **convergen** a ella. Para un equilibrio:
$$
\|x(0)-x_e\|<\delta\;\Longrightarrow\;\|x(t)-x_e\|<\epsilon\quad\text{y}\quad\lim_{t\to\infty}x(t)=x_e.\tag{5.8}
$$

> [!note] Dos aclaraciones
> - **Local o global**: todo lo anterior es *local* (vale arrancando "suficientemente cerca"). Si vale desde **cualquier** condición inicial, es *global*.
> - Las definiciones y teoremas se escriben para un equilibrio en el **origen**. Si el equilibrio está en otro lado, $x^*$, se cambia de variable $z=x-x^*$ y se estudia $z$. En control, $z$ es justamente el **error**.

![[m06_fig36.png|650]]
*Figura 8: (Åström–Murray figs. 5.7 y 5.8) Tres casos: centro (estable, no asintótico; círculos punteados de radios $\delta$ y $\epsilon$), foco estable (asintóticamente estable) y equilibrio inestable (autovalores 1 y 3).*

---

## 5. Osciladores y ciclos límite

Oscilador de Van der Pol (en la forma de la clase):
$$
\frac{dx_1}{dt}=x_2+x_1\left(1-x_1^2-x_2^2\right),\qquad \frac{dx_2}{dt}=-x_1+x_2\left(1-x_1^2-x_2^2\right).
$$
En coordenadas polares se ve claro: $\dot r=r(1-r^2)$, $\dot\varphi=-1$. Para $r<1$, $\dot r>0$ (el radio crece); para $r>1$, $\dot r<0$ (decrece). Todas las trayectorias (salvo el origen) convergen al círculo $r=1$: un **ciclo límite estable**, una oscilación de amplitud fija que no depende de la condición inicial. Esto no existe en sistemas lineales (un sistema lineal oscila con amplitud proporcional a la condición inicial).

*(La ecuación clásica de Van der Pol es $\ddot x-\mu(1-x^2)\dot x+x=0$; el sistema de arriba es la versión "de libro" de Åström–Murray, con el mismo comportamiento cualitativo pero un ciclo límite exactamente circular.)*

![[m06_fig37.png|620]]
*Figura 9: Van der Pol: retrato de fase con ciclo límite y evolución temporal (la oscilación crece hasta amplitud 1 y se mantiene).*

En clase se muestran realizaciones físicas de estos osciladores: un circuito analógico con amplificadores operacionales, el oscilador original de Van der Pol con un triodo y el oscilador con diodo túnel. En todos, un elemento con resistencia negativa inyecta energía cuando la amplitud es chica y la disipa cuando es grande: eso sostiene el ciclo límite.

---

## 6. Estabilidad de Lyapunov

### 6.1 Definiciones

Una **función de Lyapunov** $V:\mathbb R^n\to\mathbb R$ es una función tipo "energía" que sirve para determinar la estabilidad de un sistema. Sea $B_r=B_r(0)$ una bola de radio $r$ alrededor del origen.
- $V$ continua es **definida positiva** en $B_r$ si $V(x)>0$ para todo $x\in B_r$, $x\neq0$, y $V(0)=0$.
- $V$ es **definida negativa** en $B_r$ si $V(x)<0$ para todo $x\in B_r$, $x\neq0$, y $V(0)=0$.
- $V$ es **semidefinida positiva** si $V(x)\ge0$ en $B_r$, pero puede ser cero en puntos distintos de $x=0$.

> [!important] Teorema 5.2 (teorema de estabilidad de Lyapunov)
> Sea $V$ una función en $\mathbb R^n$ y sea $\dot V$ su derivada temporal a lo largo de las trayectorias del sistema $\dot x=F(x)$:
> $$\dot V=\frac{\partial V}{\partial x}\frac{dx}{dt}=\frac{\partial V}{\partial x}F(x).$$
> Si existe $r>0$ tal que $V$ es definida positiva y $\dot V$ es **semidefinida negativa** en $B_r$, entonces $x=0$ es (localmente) **estable** en el sentido de Lyapunov. Si $V$ es definida positiva y $\dot V$ es **definida negativa** en $B_r$, entonces $x=0$ es (localmente) **asintóticamente estable**.

**Interpretación geométrica.** Las curvas de nivel de una función definida positiva, $V(x)=c$ con $c>0$, son contornos cerrados que rodean al origen (más chicos para $c$ más chico). $\dot V=\nabla V\cdot F$ es el producto escalar entre el gradiente (que apunta "hacia afuera", a niveles más altos) y el campo. $\dot V<0$ significa que el campo apunta hacia contornos de nivel más bajo: las trayectorias se mueven hacia valores cada vez menores de $V$ y, si $\dot V$ es definida negativa, $x$ tiene que tender a 0. Notar que **no hace falta resolver la ecuación**.

![[m06_fig38.png|380]]
*Figura 10: (Åström–Murray fig. 5.14) Curvas de nivel de $V$; $\dot V<0$ significa que $dx/dt$ forma un ángulo mayor a 90° con $\partial V/\partial x$.*

> [!example] Ejemplo: oscilador amortiguado
> $\dfrac{dx_1}{dt}=x_2$, $\dfrac{dx_2}{dt}=-x_1-\alpha x_2$, con $\alpha>0$. Autovalores $\lambda=\dfrac{-\alpha\pm\sqrt{\alpha^2-4}}{2}$ (parte real negativa: ya sabemos que es asintóticamente estable). Con Lyapunov:
> $$V(x)=\tfrac12x_1^2+\tfrac12x_2^2,\qquad \dot V=x_1\dot x_1+x_2\dot x_2=x_1x_2+x_2(-x_1-\alpha x_2)=-\alpha x_2^2.$$
> $\dot V$ es sólo **semidefinida** negativa (vale cero en todo el eje $x_2=0$): el Teorema 5.2 sólo garantiza estabilidad. Para probar la estabilidad asintótica hace falta Krasovski–LaSalle (sección 7).

> [!example] Ejemplo: péndulo
> $\dfrac{dx_1}{dt}=x_2$, $\dfrac{dx_2}{dt}=-\sin x_1$ (péndulo sin rozamiento, $x_1$ medido **desde abajo**; ojo, otra convención que la de la sección 3.1). El equilibrio $x_1=x_2=0$ es el péndulo colgando. Elegimos la energía total como función de Lyapunov:
> $$V(x)=1-\cos x_1+\tfrac12x_2^2\approx\tfrac12x_1^2+\tfrac12x_2^2.$$
> La aproximación de Taylor muestra que es definida positiva para $x$ chico. Su derivada:
> $$\dot V=\dot x_1\sin x_1+\dot x_2x_2=x_2\sin x_1-x_2\sin x_1=0.$$
> $\dot V=0$ es semidefinida negativa ⇒ el equilibrio es **estable pero no necesariamente asintóticamente estable**. Físicamente: perturbado, el péndulo se mueve en una trayectoria de energía constante (oscila para siempre).

![[m06_fig39.png|620]]
*Figura 11: Izquierda: sin rozamiento las trayectorias son curvas de nivel de $V$ ($\dot V=0$). Derecha: con rozamiento ($\dot V=-\xi x_2^2\le0$) las trayectorias atraviesan las curvas de nivel hacia adentro y terminan en el origen.*

### 6.2 Lyapunov para sistemas LTI

Para $\dfrac{dx}{dt}=Ax$ se propone una forma cuadrática
$$
V(x)=x^TPx,\qquad P\in\mathbb R^{n\times n},\quad P=P^T.
$$
$V$ es definida positiva si y sólo si $P$ es una matriz **definida positiva** ($x^TPx>0$ para todo $x\neq0$; se escribe $P\succ0$). Para $P$ simétrica, esto equivale a que todos sus autovalores sean reales y positivos; para una $2\times2$ alcanza con $p_{11}>0$ y $\det P>0$ (criterio de Sylvester). Derivando:
$$
\dot V=\dot x^TPx+x^TP\dot x=x^TA^TPx+x^TPAx=x^T(A^TP+PA)x=:-x^TQx.
$$
Pedir $\dot V$ definida negativa (estabilidad asintótica) equivale a pedir $Q\succ0$. Para encontrar una función de Lyapunov basta elegir $Q\succ0$ y resolver la **ecuación de Lyapunov**:
$$
A^TP+PA=-Q\tag{5.17}
$$
Es una ecuación **lineal** en los elementos de $P$ (álgebra lineal). Siempre tiene solución si todos los autovalores de $A$ están en el semiplano izquierdo, y la solución $P$ es definida positiva si $Q$ lo es. Por lo tanto, **siempre es posible encontrar una función de Lyapunov cuadrática para un sistema lineal estable**. (Sin amortiguamiento no funciona: el sistema no es asintóticamente estable y la ecuación no tiene solución $P\succ0$.)

> [!example] Ejemplo 5.12: sistema masa–resorte
> $\dfrac{dx_1}{dt}=x_2$, $\dfrac{dx_2}{dt}=-\dfrac kmx_1-\dfrac bmx_2$, con $m,b,k>0$ (con $k=m$ y $b/m=\alpha$ es el ejemplo anterior). Elegimos $Q=I$:
> $$\begin{bmatrix}0&-k/m\\1&-b/m\end{bmatrix}\begin{bmatrix}p_{11}&p_{12}\\p_{12}&p_{22}\end{bmatrix}+\begin{bmatrix}p_{11}&p_{12}\\p_{12}&p_{22}\end{bmatrix}\begin{bmatrix}0&1\\-k/m&-b/m\end{bmatrix}=\begin{bmatrix}-1&0\\0&-1\end{bmatrix}.$$
> Igualando elemento a elemento:
> $$-\frac{2k}{m}p_{12}=-1,\qquad p_{11}-\frac bmp_{12}-\frac kmp_{22}=0,\qquad 2p_{12}-\frac{2b}{m}p_{22}=-1.$$
> Resolviendo (de la primera, luego la tercera, luego la segunda):
> $$p_{12}=\frac{m}{2k},\qquad p_{22}=\frac{m(m+k)}{2bk},\qquad p_{11}=\frac{b^2+k(m+k)}{2bk}\quad\Rightarrow\quad P=\begin{bmatrix}\dfrac{k^2+km+b^2}{2bk}&\dfrac{m}{2k}\\[2mm]\dfrac{m}{2k}&\dfrac{m(k+m)}{2bk}\end{bmatrix}.$$
> Se verifica que $P\succ0$ ($p_{11}>0$ y $\det P>0$), así que $V=x^TPx$ prueba estabilidad asintótica, y con $\dot V=-x^Tx$ **definida** negativa (a diferencia de la energía física, cuya derivada sólo era semidefinida).

---

## 7. Principio de invariancia de Krasovski–LaSalle

### 7.1 Motivación

Muchas veces la función natural (la energía) cumple $V(x)>0$ para $x\neq0$ pero $\dot V$ es solamente **semidefinida** negativa, $\dot V\le0$, no definida negativa ($\dot V<0$). Lyapunov sólo nos da estabilidad. Las ideas de Krasovski–LaSalle sirven para garantizar la **estabilidad asintótica** también en este caso. (Ver también https://underactuated.mit.edu/lyapunov.html.)

### 7.2 Conjuntos invariantes

Para $\dfrac{dx}{dt}=F(x)$ (5.21), sea $x(t;a)$ la solución en el tiempo $t$ que parte de $a$ en $t_0=0$.
- El **conjunto $\omega$-límite** de una trayectoria $x(t;a)$ es el conjunto de todos los puntos $z\in\mathbb R^n$ tales que existe una sucesión estrictamente creciente de tiempos $t_n$ con $x(t_n;a)\to z$ cuando $n\to\infty$. (Son los puntos a los que la trayectoria vuelve a acercarse indefinidamente: "adonde termina yendo".)
- Un conjunto $M\subset\mathbb R^n$ es **invariante** si para todo $b\in M$ se cumple $x(t;b)\in M$ para todo $t\ge0$. Dicho de otro modo: **una vez que entrás al conjunto, nunca salís**.
- Se puede probar que el conjunto $\omega$-límite de toda trayectoria es cerrado e invariante.

Ejemplos de conjuntos invariantes:
1. **Puntos de equilibrio**: un único punto $x^*$ con $F(x^*)=0$. Ej.: en $\dot x=-x$, el origen $S=\{0\}$ es invariante: si $x(0)=0$, $x(t)=0$ para todo $t$.
2. **Órbitas periódicas (ciclos límite)**: trayectoria cerrada correspondiente a una solución periódica. Ej.: en polares $\dot r=r(1-r^2)$, $\dot\theta=1$, el círculo unitario $S=\{x^2+y^2=1\}$ es invariante.
3. **Subespacios propios**: los autoespacios de un sistema lineal $\dot x=Ax$. Ej.: $\dot x_1=-x_1$, $\dot x_2=-2x_2$: los ejes $S_1=\{x_2=0\}$ y $S_2=\{x_1=0\}$ son invariantes; si arranca en el eje $x_1$ ($x_2(0)=0$), $x_2(t)$ queda en 0 para siempre.
4. **Conjuntos de nivel y leyes de conservación**: conjuntos definidos por $V(x)=C$ donde $V$ es una cantidad conservada ($dV/dt=0$). Ej.: oscilador armónico sin amortiguamiento $\dot x_1=x_2$, $\dot x_2=-x_1$; la energía $E=\tfrac12x_1^2+\tfrac12x_2^2=C$ define círculos concéntricos, y cada círculo es un conjunto invariante cerrado.

### 7.3 El teorema

> [!important] Teorema 5.4 (principio de Krasovski–LaSalle)
> Sea $V:\mathbb R^n\to\mathbb R$ una función localmente definida positiva tal que en el conjunto compacto $\Omega_r=\{x\in\mathbb R^n:V(x)\le r\}$ se cumple $\dot V(x)\le0$. Definimos
> $$S=\{x\in\Omega_r:\dot V(x)=0\}.$$
> Cuando $t\to\infty$, la trayectoria tiende al **mayor conjunto invariante contenido en $S$**; es decir, su conjunto $\omega$-límite está contenido en el mayor conjunto invariante de $S$. En particular, si $S$ no contiene ningún conjunto invariante salvo $x=0$, entonces 0 es **asintóticamente estable**.

> [!tip] Cómo se usa en la práctica (receta)
> 1. Encontrar $V>0$ con $\dot V\le0$.
> 2. Buscar dónde $\dot V=0$: ese es $S$.
> 3. Preguntarse: **¿puede una trayectoria quedarse para siempre dentro de $S$?** Se reemplaza la condición de $S$ en la dinámica y se ve qué exige. Si lo único que puede quedarse es el origen, hay estabilidad asintótica.
>
> Es exactamente lo que hicimos en los ejemplos 10.5 y 10.6 de Craig ("¿el sistema se puede atorar con error no nulo?", [[T08 Control no lineal y cartesiano#4.2 Ejemplo 10.6 (Krasovski–LaSalle) — por qué funcionan los robots industriales|T08 §4.2]]), que justifica el PD + gravedad del [[TP Final explicado#4.2 Control par calculado vs PD + gravedad|TP Final]].

El "mayor conjunto invariante" con $\dot V=0$ no necesita ser conexo: en el péndulo, cada punto fijo es un conjunto invariante con $\dot V=0$, así que el mayor conjunto invariante es la unión de todos los puntos fijos. Además hay variantes del teorema que trabajan sobre una región: la energía del péndulo no es radialmente no acotada (es finita cuando $\theta\to\infty$), pero alcanza con observar que $x(t)$ está acotada. En el péndulo con rozamiento, todo estado con $\dot\theta=0$ tiene $\dot E=0$, pero sólo los puntos fijos están en el mayor conjunto invariante.

> [!example] Krasovski–LaSalle: ejemplo simple
> $$\begin{bmatrix}\dot x_1\\\dot x_2\end{bmatrix}=\begin{bmatrix}0&1\\-1&-\xi\end{bmatrix}\begin{bmatrix}x_1\\x_2\end{bmatrix},\qquad \begin{bmatrix}x_1(0)\\x_2(0)\end{bmatrix}=\begin{bmatrix}x_{10}\\x_{20}\end{bmatrix},\qquad V(x)=\frac{x_1^2+x_2^2}{2}.$$
> $$\dot V=\nabla V(x)\cdot f(x)=[x_1\ \ x_2]\begin{bmatrix}x_2\\-x_1-\xi x_2\end{bmatrix}=-\xi x_2^2\le0.$$
> - El conjunto $S$ está dado por todos los puntos de $\mathbb R^2$ tales que $x_2=0$.
> - ¿Qué trayectorias pueden quedarse en $S$? Si $x_2\equiv0$ entonces $\dot x_2=0=-x_1$, o sea $x_1=0$. El mayor invariante de $S$ es el origen: las trayectorias tienden a él.
> - Ya sabíamos que el oscilador amortiguado era estable (autovalores), pero Krasovski–LaSalle nos lo confirma con la energía, que es la función natural.

---

## 8. Ejercicio resuelto

> [!example] Enunciado
> Masa–resorte–amortiguador con $m=k=b=1$: $\dot x_1=x_2$, $\dot x_2=-x_1-x_2$. (a) ¿Es estable por autovalores? (b) Encontrar $V=x^TPx$ resolviendo $A^TP+PA=-I$. (c) Probar estabilidad asintótica con la energía física y LaSalle.
>
> **(a)** $A=\begin{bmatrix}0&1\\-1&-1\end{bmatrix}$; $\det(\lambda I-A)=\lambda^2+\lambda+1=0\Rightarrow\lambda=-\tfrac12\pm j\tfrac{\sqrt3}{2}$. Parte real negativa ⇒ asintóticamente estable.
>
> **(b)** Propongo $P=\begin{bmatrix}p_1&p_2\\p_2&p_3\end{bmatrix}$. Haciendo los productos:
> $$A^TP+PA=\begin{bmatrix}-2p_2 & p_1-p_2-p_3\\ p_1-p_2-p_3 & 2p_2-2p_3\end{bmatrix}=\begin{bmatrix}-1&0\\0&-1\end{bmatrix}$$
> Elemento (1,1): $-2p_2=-1\Rightarrow p_2=\tfrac12$. Elemento (2,2): $2p_2-2p_3=-1\Rightarrow p_3=1$. Elemento (1,2): $p_1-p_2-p_3=0\Rightarrow p_1=\tfrac32$. (Coincide con el ejemplo 5.12 con $m=k=b=1$.)
>
> $P=\begin{bmatrix}1{,}5&0{,}5\\0{,}5&1\end{bmatrix}$: $p_{11}=1{,}5>0$ y $\det P=1{,}5-0{,}25=1{,}25>0\Rightarrow P\succ0$ ✓. Entonces $V=1{,}5x_1^2+x_1x_2+x_2^2$ y $\dot V=-(x_1^2+x_2^2)<0$: asintóticamente estable directo por Lyapunov.
>
> **(c)** Con la energía física $V=\tfrac12x_1^2+\tfrac12x_2^2$: $\dot V=x_1x_2+x_2(-x_1-x_2)=-x_2^2\le0$. Sólo semidefinida, así que aplico LaSalle: $S=\{x_2=0\}$; si la trayectoria se quedara en $S$ para siempre, $x_2\equiv0\Rightarrow\dot x_2=0\Rightarrow-x_1=0\Rightarrow x_1=0$. El único punto de $S$ donde se puede quedar es el origen ⇒ asintóticamente estable ✓.

> [!example]- Preguntas de examen típicas
> 1. Estabilidad de $\dot x=Ax$ por autovalores (incluye caso Jordan).
> 2. Proponer $V$ y concluir estabilidad / estabilidad asintótica (con LaSalle).
> 3. Resolver $A^TP+PA=-Q$ para un 2×2.
> 4. Linealizar un péndulo invertido y diseñar realimentación de estados.
> 5. Definiciones $\epsilon$–$\delta$.

---

## 9. Lo más importante (resumen para no meterse de más)

> [!abstract] Si sólo vas a leer una parte de esta nota, que sea esta
> **1. Estable vs. asintóticamente estable.**
> - **Estable**: si arrancás cerca del equilibrio, te quedás cerca (no te escapás). Ej.: péndulo sin rozamiento, oscila para siempre.
> - **Asintóticamente estable**: además **volvés** al equilibrio. Ej.: péndulo con rozamiento, termina quieto abajo.
>
> **2. Sistemas lineales $\dot x=Ax$: mirar los autovalores.** Si **todos** tienen parte real negativa ⇒ asintóticamente estable. Si alguno tiene parte real positiva ⇒ inestable. (Para un sistema de 2.º orden, los autovalores son los polos de [[T07 Control lineal#2. El sistema de segundo orden|T07 §2]].)
>
> **3. La idea de Lyapunov: una "energía" que nunca sube.** Para sistemas no lineales (el robot) no hay autovalores. Se busca una función $V(x)$ que:
> - sea **positiva** en todos lados y **cero sólo en el equilibrio** (como una energía, o "distancia" al objetivo), y
> - **nunca aumente** a lo largo del movimiento: $\dot V\le0$.
>
> Si la energía nunca sube, el sistema no puede escaparse ⇒ **estable**. Si además **siempre baja** ($\dot V<0$ salvo en el equilibrio) ⇒ **asintóticamente estable**. **No hace falta resolver la ecuación diferencial**: es como saber que una bolita en un bol con rozamiento termina en el fondo sin calcular su trayectoria.
>
> **4. LaSalle: cuando la energía a veces deja de bajar.** Muchas veces $\dot V\le0$ pero vale 0 en lugares que no son el equilibrio (por ejemplo, el rozamiento no disipa nada en el instante en que la velocidad es cero). LaSalle dice: fijate si el sistema **puede quedarse para siempre** donde $\dot V=0$. Si lo único que puede quedarse ahí es el equilibrio ⇒ igual es asintóticamente estable.
> - Ejemplo típico: masa–resorte con rozamiento. $\dot V=-b\dot x^2$ vale 0 cuando $\dot x=0$. ¿Se puede quedar quieto con $x\ne0$? No: el resorte lo empuja. ⇒ vuelve a $x=0$.
>
> **5. Para qué sirve en la materia.** Es lo que prueba que un **PD + compensación de gravedad** lleva al robot al punto pedido aunque no tenga el modelo completo ([[T08 Control no lineal y cartesiano#4.2 Ejemplo 10.6 (Krasovski–LaSalle) — por qué funcionan los robots industriales|T08 §4.2, ejemplo 10.6]]): se usa como $V$ la energía cinética del robot más la energía del "resorte virtual" $K_p$, se ve que $\dot V=-\dot\Theta^TK_d\dot\Theta\le0$ (el $K_d$ disipa), y LaSalle dice que no se puede quedar quieto con error. **Por eso funcionan los robots industriales con controladores simples.**
>
> **Qué saber hacer para el examen (mínimo):** decidir estabilidad por autovalores; proponer $V$ como energía, derivarla y concluir; aplicar el razonamiento de LaSalle del punto 4.

