---
tags: [automacion, teoria, primer-parcial]
fuente: "Clases 1–2 · Craig cap. 2 · Resumen 01"
---
# T01 · Descripciones espaciales y transformaciones homogéneas

> [!abstract] En una línea
> Para hablar de un robot necesitamos decir **dónde está** cada cosa (posición) y **cómo está girada** (orientación). La herramienta es atarle una **terna** a cada cuerpo y describir una terna respecto de otra con una **matriz 4×4**.

↑ [[00 Índice Automación Industrial|Índice]] · Siguiente → [[T02 Cinemática directa y DH]]

> [!info] Antes de leer
> Nada de la materia. Lo que hace falta de matemática (vectores, matrices, autovalores) está en los recuadros **Repaso** de esta nota.

---

## 1. El problema
Un robot no "ve" piezas ni mesas: ve números. Para decirle "agarrá la pieza que está ahí", tenemos que escribir *ahí* en un lenguaje matemático. La idea de Craig:

1. A cada cuerpo rígido (base, cada eslabón, la ventosa, la pieza, la mesa) le pegamos una **terna** (3 ejes ortogonales + un origen).
2. Describimos cada terna **respecto de otra**.
3. Toda tarea termina siendo una **cadena de transformaciones** entre ternas.

### Las ternas con nombre propio

![[r02_fig06.png|560]]
*Las cinco ternas estándar: base {B}, muñeca {W}, herramienta {T}, estación {S} y objetivo {G} (Craig fig. 3.27).*

| Terna | Qué es | Ejemplo en el [[TP Final explicado\|TP Final]] |
|---|---|---|
| $\{B\}$ (o $\{0\}$) | Base del robot | El pie del Dobot |
| $\{W\}$ | Muñeca (última terna "propia" del brazo) | La brida del eje 6 |
| $\{T\}$ | Herramienta (tool) | La punta de la ventosa (65 mm más abajo) |
| $\{S\}$ | Estación: referencia del entorno | La plancha de corte |
| $\{G\}$ | Objetivo (goal) | Dónde quiero que quede la ventosa |

Resolver una tarea = pedir "$\{T\}$ tiene que coincidir con $\{G\}$" y bajar hasta los ángulos de las articulaciones.

---

## 2. Posición: un vector

> [!note]+ Repaso: vectores, versores y producto escalar
> Un **vector** es una flecha: tiene dirección y largo. En 3D se escribe con 3 números, sus **componentes**: $v=(v_x,v_y,v_z)$. Un **versor** es un vector de largo 1; sirve para indicar *solo* una dirección y se marca con sombrero: $\hat X$.
>
> **Producto escalar** (da un número): $a\cdot b=a_xb_x+a_yb_y+a_zb_z=|a|\,|b|\cos\varphi$.
> - Mide cuánto apunta uno en la dirección del otro. Si son perpendiculares, da 0.
> - Si $\hat u$ es un versor, $a\cdot\hat u$ es la **proyección** de $a$ sobre esa dirección: su componente en esa dirección.
>
> **Producto vectorial** (da otro vector): $a\times b=(a_yb_z-a_zb_y,\;a_zb_x-a_xb_z,\;a_xb_y-a_yb_x)$.
> - Es **perpendicular** a $a$ y a $b$; su sentido sale de la **regla de la mano derecha** (dedos de $a$ hacia $b$, el pulgar marca $a\times b$). Su largo es $|a|\,|b|\sin\varphi$; si son paralelos da 0.
> - Se puede escribir como una matriz por un vector: $a\times b=(a\times)\,b$ con $(a\times)=\begin{bmatrix}0&-a_z&a_y\\a_z&0&-a_x\\-a_y&a_x&0\end{bmatrix}$. Esa matriz es **antisimétrica** ($S^T=-S$) y aparece varias veces en la materia.
>
> **Terna derecha**: tres versores perpendiculares ordenados de modo que $\hat X\times\hat Y=\hat Z$ (la regla de la mano derecha). Es la convención de toda la materia.


![[r01_fig01.png|520]]
*Un punto P descripto por sus tres componentes en la terna {A} (Craig fig. 2.1).*

Un punto $P$ visto desde la terna $\{A\}$:
$$
{}^{A}P = \begin{bmatrix} p_x \\ p_y \\ p_z \end{bmatrix}
$$
El superíndice de la izquierda dice **desde qué terna lo miro**. Es *la* notación de la materia: leerla siempre en voz alta ("P visto desde A").

## 3. Orientación: la matriz de rotación

![[r01_fig02.png|520]]
*Para ubicar un objeto hace falta la posición de su terna {B} y la orientación de sus ejes, ambas vistas desde {A}.*

### Paso a paso para armarla
1. Tomo los tres **versores** (vectores de largo 1 a lo largo de cada eje) de $\{B\}$: $\hat X_B, \hat Y_B, \hat Z_B$.
2. Los escribo **en coordenadas de** $\{A\}$.
3. Los pongo como **columnas**:
$$
{}^{A}_{B}R = \begin{bmatrix} {}^{A}\hat X_B & {}^{A}\hat Y_B & {}^{A}\hat Z_B \end{bmatrix}
$$

> [!tip] Cómo leerla sin pensar
> **Columna 1 = hacia dónde apunta el eje X de B, visto desde A.** Si me dan la matriz y me preguntan "¿hacia dónde mira el eje Z de la herramienta?", miro la tercera columna. En el TP Final, la ventosa "mirando para abajo" significa que la 3ª columna de la orientación de la herramienta es $(0,0,-1)$.

Cada elemento es un producto escalar entre versores (coseno del ángulo entre ejes): por eso se llaman **cosenos directores**.

### Propiedades (las preguntan)

> [!note]+ Repaso: matrices (traspuesta, inversa, determinante)
> - Una matriz por un vector da otro vector. Una buena forma de verlo: **$Ax$ es una combinación de las columnas de $A$** con pesos $x_1,x_2,\dots$ Por eso las columnas de $R$ dicen hacia dónde van los ejes.
> - **Traspuesta** $A^T$: filas ↔ columnas. Cumple $(AB)^T=B^TA^T$.
> - **Inversa** $A^{-1}$: deshace lo que hace $A$ ($A^{-1}A=I$, la identidad). Solo existe si $\det A\neq0$.
> - **Determinante**: cuánto estira la matriz los volúmenes (y si los "da vuelta", con signo negativo). $\det A=0$ significa que aplasta el espacio a una dimensión menor.
> - **Multiplicar matrices no conmuta**: en general $AB\neq BA$.

- **Ortonormal**: columnas de módulo 1 y perpendiculares entre sí → $R^{-1} = R^{T}$. Invertir una rotación es solo trasponerla.
- $\det R = +1$ (terna derecha). Una matriz ortonormal con $\det = -1$ es una **reflexión** (espejo), no una rotación.
- El conjunto de todas las matrices de rotación se llama $SO(3)$ ("grupo especial ortogonal" en 3D); es solo un nombre.
- 9 números, pero **solo 3 son independientes** (hay 6 restricciones: 3 módulos = 1 y 3 productos escalares = 0). Por eso existen representaciones con 3 parámetros (sección 6).
- **No conmutan**: girar 30° en Z y después 30° en Y **no** da lo mismo que al revés. El orden importa siempre.

### Rotaciones elementales
$$
R_X(\theta)=\begin{bmatrix}1&0&0\\0&c\theta&-s\theta\\0&s\theta&c\theta\end{bmatrix}\quad
R_Y(\theta)=\begin{bmatrix}c\theta&0&s\theta\\0&1&0\\-s\theta&0&c\theta\end{bmatrix}\quad
R_Z(\theta)=\begin{bmatrix}c\theta&-s\theta&0\\s\theta&c\theta&0\\0&0&1\end{bmatrix}
$$
Notación: $c\theta=\cos\theta$, $s\theta=\sin\theta$ (se usa en toda la materia).

Truco para recordarlas: el eje sobre el que giro tiene un **1** en su lugar y ceros en su fila y su columna; el resto es la rotación 2D de siempre, $\begin{bmatrix}c&-s\\s&c\end{bmatrix}$, aplicada a los otros dos ejes **en orden cíclico** (X→Y→Z→X). Para $R_X$ los otros dos son (Y, Z) y para $R_Z$ son (X, Y): el $-s$ queda arriba a la derecha. Para $R_Y$ el par en orden cíclico es (Z, X), es decir, Z va "primero": por eso, escrito en el orden x, y, z de la matriz, el $-s$ queda abajo a la izquierda.

**Ejemplo de que no conmutan** (30° en Z y 30° en Y): la tercera columna de $R_Z(30^\circ)R_Y(30^\circ)$ es $(0{,}433;\;0{,}25;\;0{,}866)$, pero la de $R_Y(30^\circ)R_Z(30^\circ)$ es $(0{,}5;\;0;\;0{,}866)$. El eje Z de la terna final apunta a lugares distintos según el orden.

### Dos formas de interpretar una misma $R$

![[r01_fig03.png|520]]
*Cambio de coordenadas: el punto físico es el mismo; cambian sus números al describirlo desde {A} o desde {B}.*

1. **Cambio de coordenadas** (el vector no se mueve, cambio de "anteojos"): ${}^{A}P = {}^{A}_{B}R\,{}^{B}P$.
2. **Operador** (giro físicamente el vector, todo expresado en una sola terna): $P_2 = R\,P_1$.

Es la misma matriz; cambia lo que significa. Si en un problema hay **una sola terna**, es operador; si hay **dos ternas**, es cambio de coordenadas.

---

## 4. Transformación homogénea rotación + traslación en una sola matriz

![[r01_fig05.png|560]]
*{B} girada y trasladada respecto de {A}: el mismo punto tiene coordenadas ᴬP y ᴮP distintas.*

### El problema
Si $\{B\}$ está girada **y** corrida respecto de $\{A\}$:
$$
{}^{A}P = {}^{A}_{B}R\,{}^{B}P + {}^{A}P_{B\,ORG}
$$
(primero giro, después sumo dónde está el origen de B). Funciona, pero encadenar muchas así es incómodo.

### La solución: agregar un 1
Agrego un 1 abajo de cada vector (coordenadas **homogéneas**) y armo una 4×4:
$$
\begin{bmatrix}{}^{A}P\\1\end{bmatrix}=
\underbrace{\begin{bmatrix}{}^{A}_{B}R & {}^{A}P_{B\,ORG}\\ 0\;0\;0 & 1\end{bmatrix}}_{{}^{A}_{B}T}
\begin{bmatrix}{}^{B}P\\1\end{bmatrix}
$$
Ahora **todo es multiplicar matrices**.

> [!tip] Cómo leer ${}^{A}_{B}T$
> - Bloque 3×3 de arriba a la izquierda: **cómo está girada** B (columnas = ejes de B vistos desde A).
> - Última columna: **dónde está el origen** de B visto desde A.
> - Fila de abajo: siempre $[0\;0\;0\;1]$.

Tres formas de leerla:
1. **Descripción** de la terna B desde A.
2. **Mapeo**: transforma ${}^{B}P \to {}^{A}P$.
3. **Operador**: mueve (rota y traslada) un punto dentro de una misma terna.

### Puntos vs. vectores libres
- Un **punto** (una posición) usa la $T$ completa (rota y suma el origen).
- Un **vector libre** (una dirección, una velocidad, una fuerza, una diferencia de posiciones) solo se **rota**: ${}^{A}v = {}^{A}_{B}R\,{}^{B}v$. No tiene sentido "trasladar" una velocidad.

Esto vuelve a aparecer en [[T04 Jacobiano velocidades y fuerzas]].

---

## 5. Encadenar e invertir

![[r01_fig04.png|560]]
*Varias ternas encadenadas {U}, {A}, {B}, {C}: cada una se describe respecto de otra y las matrices se multiplican.*

### Composición (la cadena)
Si conozco C desde B y B desde A:
$$
{}^{A}_{C}T = {}^{A}_{B}T\;{}^{B}_{C}T
$$
Regla mnemotécnica: **los subíndices "de adentro" se cancelan** ($B$ con $B$). Si no se cancelan, la cadena está mal armada.

### Inversa (¡no es invertir bloque a bloque!)
$$
{}^{B}_{A}T = \left({}^{A}_{B}T\right)^{-1}=
\begin{bmatrix}{}^{A}_{B}R^{T} & -{}^{A}_{B}R^{T}\,{}^{A}P_{B\,ORG}\\ 0\;0\;0 & 1\end{bmatrix}
$$

**De dónde sale, paso a paso:**
1. La orientación de A vista desde B es la inversa de la de B vista desde A: ${}^{B}_{A}R = {}^{A}_{B}R^{T}$.
2. Necesito el origen de A visto desde B, ${}^{B}P_{A\,ORG}$. Es el **mismo segmento** que ${}^{A}P_{B\,ORG}$ pero recorrido al revés (signo menos) y escrito en la otra terna (multiplico por ${}^{B}_{A}R$):
$$
{}^{B}P_{A\,ORG} = -\,{}^{A}_{B}R^{T}\,{}^{A}P_{B\,ORG}
$$

> [!warning] Error típico
> Poner $-{}^{A}P_{B\,ORG}$ como traslación de la inversa. Falta rotarlo con $R^T$.

### Ecuación de transformación (cerrar un lazo)
Si dos cadenas llegan a la misma terna, las igualo y despejo la incógnita. Ejemplo típico con las cinco ternas, paso a paso:
1. Por el lado del robot: ${}^{B}_{T}T={}^{B}_{W}T\;{}^{W}_{T}T$ (brazo + herramienta).
2. Por el lado del entorno: si quiero que la herramienta **coincida con el objetivo** ($\{T\}=\{G\}$), entonces ${}^{B}_{T}T={}^{B}_{S}T\;{}^{S}_{G}T$. Acá ${}^{B}_{S}T$ (dónde está la mesa respecto del robot) y ${}^{S}_{G}T$ (dónde está el objetivo sobre la mesa) son **datos**.
3. Igualo las dos: ${}^{B}_{W}T\;{}^{W}_{T}T={}^{B}_{S}T\;{}^{S}_{G}T$.
4. Multiplico a la derecha por la inversa de la herramienta y despejo la incógnita:
$$
{}^{B}_{W}T = {}^{B}_{S}T\;{}^{S}_{G}T\;\left({}^{W}_{T}T\right)^{-1}
$$
Eso es exactamente lo que hace la [[T03 Cinemática inversa|cinemática inversa]] antes de resolver ángulos: "¿dónde tiene que estar la muñeca para que la herramienta quede en el objetivo?".

---

## 6. Orientación con solo 3 números
Como la matriz tiene 9 números pero 3 grados de libertad, hay representaciones compactas.

### 6.1 Ángulos fijos XYZ (roll–pitch–yaw)

![[r01_fig06.png|650]]
*Ángulos fijos XYZ: las tres rotaciones γ, β, α son siempre respecto de los ejes de la terna original (Craig fig. 2.17).*

Giro siempre respecto de los **ejes fijos de la terna original**: primero $\gamma$ en X, después $\beta$ en Y, después $\alpha$ en Z.
$$
{}^{A}_{B}R_{XYZ}(\gamma,\beta,\alpha)=R_Z(\alpha)\,R_Y(\beta)\,R_X(\gamma)
$$
Ojo con el orden: **el primer giro queda a la derecha** (premultiplico cada giro nuevo porque es respecto de ejes fijos).

Resultado (conviene tenerla a mano):
$$
\begin{bmatrix}
c\alpha c\beta & c\alpha s\beta s\gamma - s\alpha c\gamma & c\alpha s\beta c\gamma + s\alpha s\gamma\\
s\alpha c\beta & s\alpha s\beta s\gamma + c\alpha c\gamma & s\alpha s\beta c\gamma - c\alpha s\gamma\\
-s\beta & c\beta s\gamma & c\beta c\gamma
\end{bmatrix}
$$
**Problema inverso** (dada $R$, sacar los ángulos). $r_{ij}$ es el elemento de la fila $i$ y columna $j$ de $R$; atan2(y, x) es el ángulo del punto (x, y) en el cuadrante correcto (se explica en el repaso de [[T03 Cinemática inversa#4. Ejemplo base RR planar (lo tenés que saber hacer de memoria)|T03 §4]]). Se mira la matriz de arriba: $r_{31}=-s\beta$ da $\beta$; con $\beta$ conocido, $r_{21}/r_{11}=s\alpha/c\alpha$ da $\alpha$ y $r_{32}/r_{33}$ da $\gamma$:
$$
\beta=\operatorname{atan2}\!\left(-r_{31},\sqrt{r_{11}^2+r_{21}^2}\right),\quad
\alpha=\operatorname{atan2}\!\left(\tfrac{r_{21}}{c\beta},\tfrac{r_{11}}{c\beta}\right),\quad
\gamma=\operatorname{atan2}\!\left(\tfrac{r_{32}}{c\beta},\tfrac{r_{33}}{c\beta}\right)
$$

> [!warning] Gimbal lock
> Si $\beta=\pm90^\circ$ → $c\beta=0$ y $\alpha,\gamma$ se indeterminan: el primer y el tercer eje quedan alineados y se pierde un grado de libertad de la representación. Le pasa a **toda** representación de 3 parámetros.

> [!note] Errata de la diapositiva
> La diapositiva llama "intrínsecas" a los ángulos fijos. Es al revés: **fijos = extrínsecos** (ejes que no se mueven), **Euler = intrínsecos** (ejes que van girando con el cuerpo).

### 6.2 Ángulos de Euler ZYX

![[r01_fig07.png|650]]
*Euler Z-Y-X: cada rotación es respecto de los ejes que ya giraron en el paso anterior (Craig fig. 2.18).*

Cada giro respecto de los **ejes ya girados**: primero Z, después el Y nuevo, después el X nuevo. Da **la misma matriz** que fijos XYZ: $R_Z(\alpha)R_Y(\beta)R_X(\gamma)$. Ahora se postmultiplica (cada giro nuevo es respecto de la terna móvil), por eso el primero queda a la izquierda. Misma singularidad.

> [!tip] Regla de oro del orden
> - Respecto de ejes **fijos** → cada giro nuevo se multiplica **a la izquierda**.
> - Respecto de ejes **móviles** → cada giro nuevo se multiplica **a la derecha**.
> Por eso "fijos X-Y-Z" y "Euler Z-Y-X" son la misma matriz leída al revés.

### 6.3 Euler ZYZ
Giro $\alpha$ en Z, después $\beta$ en el Y nuevo, después $\gamma$ en el Z nuevo: $R_Z(\alpha)R_Y(\beta)R_Z(\gamma)$.
$$
R_{Z'Y'Z'}=\begin{bmatrix}c\alpha c\beta c\gamma-s\alpha s\gamma & -c\alpha c\beta s\gamma-s\alpha c\gamma & c\alpha s\beta\\ s\alpha c\beta c\gamma+c\alpha s\gamma & -s\alpha c\beta s\gamma+c\alpha c\gamma & s\alpha s\beta\\ -s\beta c\gamma & s\beta s\gamma & c\beta\end{bmatrix}
$$
Inversa: $\beta=\operatorname{atan2}\!\left(\sqrt{r_{31}^2+r_{32}^2},\,r_{33}\right)$, $\alpha=\operatorname{atan2}\!\left(\tfrac{r_{23}}{s\beta},\tfrac{r_{13}}{s\beta}\right)$, $\gamma=\operatorname{atan2}\!\left(\tfrac{r_{32}}{s\beta},\tfrac{-r_{31}}{s\beta}\right)$.
Se indetermina en $\beta=0^\circ$ o $180^\circ$ (el primer y el último Z coinciden). Es la que se usa para la **muñeca** en la solución de Pieper ([[T03 Cinemática inversa#7. Solución de Pieper (6 GDL con muñeca esférica)|T03 §7]]). Hay 24 convenciones posibles (12 fijas + 12 Euler).

### 6.4 Ángulo–eje (Rodrigues)

> [!note]+ Repaso: autovalores y autovectores
> $Av=\lambda v$: hay direcciones especiales $v$ (**autovectores**) que la matriz no gira, solo las estira por un número $\lambda$ (**autovalor**). Se calculan resolviendo $\det(A-\lambda I)=0$.
> Para una rotación, el eje de giro es justamente la dirección que **no se mueve**: un autovector con $\lambda=1$.


![[r01_fig08.png|420]]
*Ángulo–eje: toda orientación se logra con un único giro θ alrededor de un eje K (Craig fig. 2.19).*

Toda rotación es **un solo giro** de ángulo $\theta$ alrededor de un eje $\hat K$ (teorema de Euler). El eje es el autovector de $R$ con autovalor 1 (los otros dos autovalores son $e^{\pm i\theta}$).
Problema inverso:
$$
\theta=\arccos\frac{r_{11}+r_{22}+r_{33}-1}{2},\qquad
\hat K=\frac{1}{2\sin\theta}\begin{bmatrix}r_{32}-r_{23}\\r_{13}-r_{31}\\r_{21}-r_{12}\end{bmatrix}
$$
El eje queda mal definido si $\theta\approx0^\circ$ o $180^\circ$. Se usa para **interpolar orientaciones** en trayectorias cartesianas ([[T06 Trayectorias#7. Trayectorias en espacio cartesiano]]).

**Fórmula directa de ángulo–eje (Rodrigues):** dado el eje $\hat K$ y el ángulo $\theta$,
$$
R(\hat K,\theta)=I+\sin\theta\,(\hat K\times)+(1-\cos\theta)\,(\hat K\times)^2
$$
($(\hat K\times)$ es la matriz antisimétrica del repaso de la sección 2). Chequeo: con $\hat K=\hat Z$ da exactamente $R_Z(\theta)$.

### 6.5 Cayley y cuaterniones (mención)
- **Cayley**: con la matriz **antisimétrica** ($S^T=-S$) $S=(s\times)$, que es "hacer producto vectorial con $s$", $R=(I-S)(I+S)^{-1}$ siempre es rotación. La misma $S$ reaparece como matriz de velocidad angular ([[T04 Jacobiano velocidades y fuerzas]]). (La diapositiva dice que "el determinante es uno"; en realidad $\det(I+S)=1+\|s\|^2>0$, que alcanza para que sea invertible.)
- **Cuaterniones**: 4 números con norma 1, $q_0=\cos(\theta/2)$, $(q_x,q_y,q_z)=\hat K\sin(\theta/2)$. Sin singularidades y buenos para interpolar.

### Tabla comparativa
| Representación | Parámetros | Lo bueno | Lo malo |
|---|---|---|---|
| Matriz $R$ | 9 (6 restricciones) | Se compone multiplicando | Ocupa mucho |
| Fijos / Euler | 3 | Intuitivo | Gimbal lock |
| Ángulo–eje | 3–4 | Un solo giro, bueno para interpolar | Eje indefinido en 0° y 180° |
| Cuaterniones | 4 (norma 1) | Sin singularidades | Menos intuitivo |
| $T$ homogénea | 12 | Posición + orientación juntas | Redundante |

---

## 7. Dónde aparece en los TPs
- **TP Final**: la cadena cámara → plancha → robot ([[TP Final explicado#5.1 Calibración cámara a plancha (homografía)]]) es una cadena de transformaciones; la pose que se le manda al Dobot es posición + ángulos fijos $(r_x,r_y,r_z)=(180°,0,r_z)$: ventosa apuntando abajo y giro de muñeca $r_z$.
- **TP Control**: la terna de restricción $\{C\}$ de la pared es una rotación de 45° ([[TP Control explicado#3. La pared y la terna C]]).

## 8. Ejercicio resuelto
**Enunciado.** La terna $\{B\}$ está girada 30° alrededor de $\hat Z_A$ y su origen está en ${}^{A}P_{B\,ORG}=(10,5,0)$. Un punto tiene ${}^{B}P=(3,7,0)$. Calcular ${}^{A}P$ y verificar volviendo con la inversa.

**Paso 1 — la rotación.** Giro alrededor de Z: ${}^{A}_{B}R=R_Z(30^\circ)$, con $\cos30^\circ=0{,}866$ y $\sin30^\circ=0{,}5$:
$$
{}^{A}_{B}R=\begin{bmatrix}0{,}866&-0{,}5&0\\0{,}5&0{,}866&0\\0&0&1\end{bmatrix}
$$
Chequeo de lectura: la primera columna $(0{,}866;\,0{,}5;\,0)$ es el eje $\hat X_B$ visto desde $\{A\}$: apunta 30° por encima de $\hat X_A$. ✔

**Paso 2 — girar el punto.** ${}^{A}_{B}R\,{}^{B}P=(0{,}866\cdot3-0{,}5\cdot7;\;0{,}5\cdot3+0{,}866\cdot7;\;0)=(-0{,}902;\;7{,}562;\;0)$.

**Paso 3 — sumar el origen.** ${}^{A}P=(-0{,}902+10;\;7{,}562+5;\;0)=(9{,}098;\;12{,}562;\;0)$.

Lo mismo en una sola cuenta con la homogénea:
$$
{}^{A}_{B}T=\begin{bmatrix}0{,}866&-0{,}5&0&10\\0{,}5&0{,}866&0&5\\0&0&1&0\\0&0&0&1\end{bmatrix},\qquad
{}^{A}_{B}T\begin{bmatrix}3\\7\\0\\1\end{bmatrix}=\begin{bmatrix}9{,}098\\12{,}562\\0\\1\end{bmatrix}
$$

**Paso 4 — verificar con la inversa** (sección 5): ${}^{B}P={}^{A}_{B}R^{T}\left({}^{A}P-{}^{A}P_{B\,ORG}\right)=R^T(-0{,}902;\;7{,}562;\;0)$
$=(0{,}866\cdot(-0{,}902)+0{,}5\cdot7{,}562;\;-0{,}5\cdot(-0{,}902)+0{,}866\cdot7{,}562;\;0)=(3{,}0;\;7{,}0;\;0)$. ✔ Volvimos al punto original.

> [!example]- Preguntas de examen típicas
> 1. Demostrar que $\det R=1$ para una rotación (columnas ortonormales + terna derecha: $\det R = \hat X\cdot(\hat Y\times\hat Z)=\hat X\cdot\hat X=1$).
> 2. Calcular ${}^{B}_{C}T$ dadas otras ternas encadenadas (cancelar subíndices, usar inversas).
> 3. Dada una $R$, sacar ángulos fijos XYZ o ángulo–eje.
> 4. ¿Por qué no conmutan las rotaciones? (Ejemplo con 30° en Z y 30° en Y.)
> Ejercicios recomendados en el cronograma: Craig cap. 2: 2, 4, 11, 13, 28, 32.
