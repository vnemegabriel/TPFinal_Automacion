---
tags: [automacion, teoria, primer-parcial]
fuente: "Clases 5–6 · Craig cap. 4 · Resumen 03"
---
# T03 · Cinemática inversa

> [!abstract] En una línea
> **Cinemática inversa**: me dan dónde quiero la herramienta → calculo qué ángulos tienen que tener las articulaciones. Es la pregunta al revés de la [[T02 Cinemática directa y DH|directa]], y es mucho más difícil: ecuaciones **no lineales**, puede haber **varias soluciones** o **ninguna**.

← [[T02 Cinemática directa y DH]] · ↑ [[00 Índice Automación Industrial|Índice]] · → [[T04 Jacobiano velocidades y fuerzas]]

> [!info] Antes de leer
> [[T02 Cinemática directa y DH]]. La trigonometría que se usa (atan2, ley de los cosenos) está en el **Repaso** de la sección 4.

---

## 1. Planteo en 3 pasos
Es la ecuación de transformación de [[T01 Descripciones espaciales#Ecuación de transformación (cerrar un lazo)|T01 §5]]: quiero que la herramienta $\{T\}$ coincida con el objetivo $\{G\}$.
1. El objetivo está dado sobre la estación: ${}^{S}_{G}T$. Le saco la herramienta (dato) para saber dónde tiene que estar la muñeca: ${}^{S}_{W}T={}^{S}_{G}T\,\left({}^{W}_{T}T\right)^{-1}$.
2. Lo paso a la base con la ubicación de la estación (dato): ${}^{B}_{W}T={}^{B}_{S}T\;{}^{S}_{W}T$.
3. Resuelvo ${}^{B}_{W}T = {}^{0}_{n}T(\theta_1,\dots,\theta_n)$ para los $\theta_i$.

## 2. ¿Cuántas ecuaciones hay?
Igualar dos matrices 4×4 parece dar 12 ecuaciones (9 de rotación + 3 de posición), pero de las 9 de rotación solo **3 son independientes** (ortonormalidad). Entonces son **6 ecuaciones no lineales** (3 orientación + 3 posición). Un robot de 6 GDL tiene 6 incógnitas: en principio "cierra".

> [!important] Resultado clave
> Todo manipulador serie de 6 GDL (R y/o P) es **resoluble**: existe un algoritmo que encuentra todas sus soluciones. Pero en general ese algoritmo es **numérico** (por ejemplo, resolver un polinomio de grado alto). No hay que confundirlo con un método iterativo que da una sola solución (sección 8). Hay solución **cerrada** (analítica) solo en casos particulares: **varios ejes que se cortan** o muchos $\alpha_i$ iguales a $0^\circ$ o $\pm90^\circ$. Por eso los robots industriales se diseñan así a propósito.

### Tres preguntas distintas
1. **Existencia**: ¿hay solución? → depende del **espacio de trabajo**.
2. **Multiplicidad**: ¿cuántas? → elegir la "más cercana" a la configuración actual (mínimo movimiento articular), y que no choque.
3. **Método**: ¿cerrado o numérico?

---

## 3. Existencia el espacio de trabajo

![[r03_fig01.png|650]]
*Izquierda: el espacio de trabajo del RR planar es un anillo; las dos configuraciones punteadas son codo arriba y codo abajo. Derecha: ángulos que se usan en la solución.*

- **Alcanzable**: puntos a los que llega con **alguna** orientación.
- **Diestro**: puntos a los que llega con **todas** las orientaciones. Diestro ⊂ alcanzable.
- Lo reducen: **límites articulares** y **pocos GDL**.
- Se analiza el espacio de la **muñeca** $\{W\}$ (es del robot); el de la herramienta cambia con cada herramienta.

**RR planar sin límites ($l_1, l_2$):**
- Alcanzable = **anillo** de radio externo $l_1+l_2$ e interno $|l_1-l_2|$.
- Diestro: si $l_1=l_2$, solo el origen; si $l_1\neq l_2$, vacío.

> [!example]- Ejercicio de clase con límites
> $l_1=\tfrac12 l_2$, $0\le\theta_1\le90^\circ$, $0\le\theta_2\le180^\circ$. La distancia a la punta es $\rho=\sqrt{l_1^2+l_2^2+2l_1l_2c_2}$, que va de $l_1+l_2=\tfrac32l_2$ ($\theta_2=0$) a $l_2-l_1=\tfrac12 l_2$ ($\theta_2=180°$). Como $\theta_1$ barre 90°, el alcanzable es **un cuarto de anillo** (y como $\theta_2\ge0$, con una sola "mano" de codo). Diestro: vacío.

En el [[TP Final explicado#3. Parte 1 Modelo del Dobot E6|TP Final]] el espacio de trabajo se dibujó **por Monte Carlo**: 5000 configuraciones al azar dentro de los límites articulares → cinemática directa → nube de puntos.

---

## 4. Ejemplo base RR planar (lo tenés que saber hacer de memoria)

> [!note]+ Repaso: ley de los cosenos y atan2
> - **Ley de los cosenos**: en un triángulo de lados $a,b,c$, con $\gamma$ el ángulo opuesto a $c$: $c^2=a^2+b^2-2ab\cos\gamma$. Generaliza Pitágoras (si $\gamma=90^\circ$, el último término es 0).
> - **atan2(y, x)**: el ángulo del punto $(x,y)$ medido desde el eje $x$, en el **cuadrante correcto** (entre −180° y 180°). $\arctan(y/x)$ no distingue $(1,1)$ de $(-1,-1)$ porque el cociente es el mismo; atan2 mira los signos de $x$ e $y$ por separado.
> - En inglés la cinemática inversa es *inverse kinematics*: por eso a veces aparece abreviada **IK**.

Datos: $x, y$. Incógnitas: $\theta_1,\theta_2$. Directa: $x=l_1c_1+l_2c_{12}$, $y=l_1s_1+l_2s_{12}$.

### Método algebraico, paso a paso

![[r03_fig02.png|480]]
*El triángulo L₁, L₂ y la diagonal c = √(x²+y²): con la ley de los cosenos salen los ángulos α, β, γ.*

**Paso 1 — eliminar $\theta_1$.** Elevo al cuadrado $x$ e $y$ y sumo. Los términos cruzados se simplifican con $c_1c_{12}+s_1s_{12}=c_2$:
$$
x^2+y^2 = l_1^2+l_2^2+2l_1l_2c_2
$$
(es la **ley de los cosenos** del triángulo $l_1$, $l_2$, diagonal).

**Paso 2 — despejar $\theta_2$.**
$$
c_2=\frac{x^2+y^2-l_1^2-l_2^2}{2l_1l_2},\qquad s_2=\pm\sqrt{1-c_2^2},\qquad \theta_2=\operatorname{atan2}(s_2,c_2)
$$
- Hay solución **solo si** $|c_2|\le1$ (punto dentro del anillo).
- El $\pm$ da las **dos soluciones**: codo arriba / codo abajo.

**Paso 3 — despejar $\theta_1$.** Con $\theta_2$ conocido, la punta es "una flecha de largo $l_1$ más otra de largo $l_2$ girada $\theta_2$". Equivale a un único vector $(k_1,k_2)=(l_1+l_2c_2,\;l_2s_2)$ girado $\theta_1$:
$$
\theta_1=\operatorname{atan2}(y,x)-\operatorname{atan2}(l_2s_2,\;l_1+l_2c_2)
$$
> [!tip] Intuición del paso 3
> $\operatorname{atan2}(y,x)$ es el ángulo de la **diagonal** (base → punta). $\operatorname{atan2}(l_2s_2, l_1+l_2c_2)$ es cuánto "se dobla" esa diagonal respecto del primer eslabón por culpa del codo. El primer eslabón apunta a la diagonal **menos** ese ángulo.

**Paso 4 (si es RRR con orientación $\phi$):** $\theta_3=\phi-\theta_1-\theta_2$.

Es **exactamente** la función `cin_inversa` del [[TP Control explicado#2. El modelo del robot RR|TP Control]].

### Método geométrico

![[r03_fig03.png|380]]
*Planar de 3 GDL: la pose de la muñeca (x, y, φ) depende de θ₁, θ₂, θ₃.*


![[r03_fig04.png|520]]
*Solución geométrica: β es el ángulo de la diagonal al objetivo y ψ el ángulo entre la diagonal y el eslabón 1.*

Mismo resultado mirando triángulos. Uso las letras de la figura de la sección 4 (la del RR, con $c=\sqrt{x^2+y^2}$):
1. **Ángulo de la diagonal**: $\gamma=\operatorname{atan2}(y,x)$.
2. **Ángulo interior del codo $\beta$**, con la ley de los cosenos en el triángulo $L_1,L_2,c$ (el lado $c$ está enfrente de $\beta$): $c^2=L_1^2+L_2^2-2L_1L_2\cos\beta$ → $\cos\beta=\dfrac{L_1^2+L_2^2-c^2}{2L_1L_2}$. Como $\theta_2$ es lo que le falta a $\beta$ para llegar a 180°: $\theta_2=\pi-\beta$.
3. **Ángulo $\alpha$ entre el eslabón 1 y la diagonal**, otra vez ley de los cosenos (ahora el lado enfrente es $L_2$): $L_2^2=L_1^2+c^2-2L_1c\cos\alpha$ → $\cos\alpha=\dfrac{L_1^2+c^2-L_2^2}{2L_1c}$.
4. El primer eslabón está $\alpha$ por debajo de la diagonal: $\theta_1=\gamma-\alpha$. La otra solución (el codo del otro lado) es $\theta_1=\gamma+\alpha$, $\theta_2=-(\pi-\beta)$.

La figura del planar de 3 GDL (Craig) usa otras letras para lo mismo: **$\beta$ es el ángulo de la diagonal** (nuestro $\gamma$) y **$\psi$ el ángulo entre la diagonal y el eslabón 1** (nuestro $\alpha$): $\theta_1=\beta\pm\psi$. Luego $\theta_3=\phi-\theta_1-\theta_2$.

Para robots 3D: **partir la geometría espacial en varios planos** y resolver cada uno así.

> [!warning] Siempre atan2, nunca atan
> $\operatorname{atan2}(y,x)$ devuelve el ángulo en el cuadrante correcto, en $(-\pi,\pi]$, y no divide por cero. $\arctan(y/x)$ confunde cuadrantes.

---

## 5. Herramientas algebraicas para "despejar un ángulo"
### Una ecuación $a\cos\theta+b\sin\theta=c$
Sustitución del ángulo mitad $u=\tan(\theta/2)$: $\cos\theta=\frac{1-u^2}{1+u^2}$, $\sin\theta=\frac{2u}{1+u^2}$. Queda una cuadrática:
$$
(a+c)u^2-2bu+(c-a)=0\;\Rightarrow\;\theta=2\arctan\frac{b\pm\sqrt{a^2+b^2-c^2}}{a+c}
$$
Hay solución real si $a^2+b^2\ge c^2$. Si $a+c=0$, $\theta=180^\circ$.

### Un par $x=k_1c-k_2s$, $y=k_1s+k_2c$
$$
\theta=\operatorname{atan2}(y,x)-\operatorname{atan2}(k_2,k_1)
$$

---

## 6. Robots con menos de 6 GDL: el subespacio
Con $n<6$ GDL el robot solo alcanza un **subconjunto** de poses. Para caracterizarlo: escribo ${}^{B}_{W}T$ y cuento cuántos parámetros independientes aparecen; tiene que coincidir con los GDL.
- Planar RRR: solo aparecen $(x,y,\phi)$.
- Planar RR: solo $(x,y)$; la orientación queda atada a la posición.

Si el objetivo cae **fuera** del subespacio, no hay solución exacta. El criterio de Craig: **priorizar la posición** y aproximar la orientación. Se pone la herramienta en la posición deseada y, entre las orientaciones que el robot puede tener ahí, se elige la más parecida a la pedida. En la práctica eso suele ser "proyectar" el eje deseado de la herramienta sobre el plano de orientaciones que el robot alcanza (si el robot no puede inclinar la herramienta fuera de un plano, se usa la componente del eje deseado que cae en ese plano).

---

## 7. Solución de Pieper (6 GDL con muñeca esférica)
> [!important] Condición de Pieper
> Si **tres ejes consecutivos se cortan en un punto** (muñeca esférica: ejes 4, 5, 6), hay solución cerrada.
> (Errata de la diapositiva: dice "ejes perpendiculares"; lo correcto es **que se cortan**.)

### Idea: desacoplar posición y orientación

![[r03_fig05.png|480]]
*Robot con los ejes 4, 5 y 6 cortándose en un punto (muñeca esférica): la posición de ese punto, ⁰P₄ORG, depende solo de θ₁, θ₂, θ₃.*

1. El punto donde se cortan los ejes 4–5–6 (el **centro de la muñeca**) **no se mueve** al girar $\theta_4,\theta_5,\theta_6$.
2. Entonces su posición depende solo de $\theta_1,\theta_2,\theta_3$ → resuelvo **posición** con 3 ecuaciones y 3 incógnitas.
3. Con $\theta_1..\theta_3$ conocidos, calculo ${}^{0}_{3}R$ y la rotación que falta, ${}^{3}_{6}R={}^{0}_{3}R^{T}\,{}^{0}_{6}R$, se resuelve como unos **ángulos de Euler** → $\theta_4,\theta_5,\theta_6$. Para una muñeca de ejes que se cortan y son perpendiculares (como la del PUMA) es la convención **Z-Y-Z** de [[T01 Descripciones espaciales#6.3 Euler ZYZ|T01 §6.3]], con los signos que dependan de cómo se eligieron las ternas.

### El truco del desarrollo
La idea es escribir la posición del centro de la muñeca, ${}^{0}P_{4ORG}=(x,y,z)$, "por capas", de afuera hacia adentro, con funciones auxiliares que solo sirven para ordenar la cuenta:

1. **Capa de $\theta_3$.** El centro de muñeca visto desde $\{2\}$: $(f_1,f_2,f_3)={}^{2}_{3}T\;{}^{3}P_{4ORG}$, con
$f_1=a_3c_3+d_4s\alpha_3s_3+a_2$, $\;f_2=a_3c\alpha_2s_3-d_4s\alpha_3c\alpha_2c_3-d_4s\alpha_2c\alpha_3-d_3s\alpha_2$, $\;f_3=a_3s\alpha_2s_3-d_4s\alpha_3s\alpha_2c_3+d_4c\alpha_2c\alpha_3+d_3c\alpha_2$.
Solo dependen de $\theta_3$ (y de medidas fijas).
2. **Capa de $\theta_2$.** Visto desde $\{1\}$: $(g_1,g_2,g_3)$ con
$g_1=c_2f_1-s_2f_2+a_1$, $\;g_2=s_2c\alpha_1f_1+c_2c\alpha_1f_2-s\alpha_1f_3-d_2s\alpha_1$, $\;g_3=s_2s\alpha_1f_1+c_2s\alpha_1f_2+c\alpha_1f_3+d_2c\alpha_1$.
3. **Capa de $\theta_1$.** En la base: $x=c_1g_1-s_1g_2$, $\;y=s_1g_1+c_1g_2$, $\;z=g_3$.

Ahora el truco: $\theta_1$ es un giro alrededor de $\hat Z_0$, así que **no cambia la distancia al origen ni la altura**. Calculando $r=x^2+y^2+z^2=g_1^2+g_2^2+g_3^2$ y mirando $z=g_3$, $\theta_1$ desaparece. Llamando $k_1=f_1$, $k_2=-f_2$, $k_3=f_1^2+f_2^2+f_3^2+a_1^2+d_2^2+2d_2f_3$ y $k_4=f_3c\alpha_1+d_2c\alpha_1$ (todas funciones solo de $\theta_3$), quedan:
$$
r=(k_1c_2+k_2s_2)2a_1+k_3,\qquad z=(k_1s_2-k_2c_2)s\alpha_1+k_4
$$
- Caso $a_1=0$: $r=k_3(\theta_3)$ → sale $\theta_3$ directo.
- Caso $s\alpha_1=0$: $z=k_4(\theta_3)$ → sale $\theta_3$ directo.
- Caso general: elevo al cuadrado y sumo para eliminar $\theta_2$ → polinomio de grado 4 en $u=\tan(\theta_3/2)$ (todavía "forma cerrada").

Luego $\theta_2$ y $\theta_1$ salen de las ecuaciones restantes.

### Cuántas soluciones
Máximo de soluciones de un manipulador 6R **general** (cualquier robot de 6 rotacionales, no solo los de Pieper), según cuántos $a_i$ son cero (Craig):
| $a_i$ nulos | Soluciones |
|---|---|
| $a_1=a_3=a_5=0$ | ≤ 4 |
| $a_3=a_5=0$ | ≤ 8 |
| $a_3=0$ | ≤ 16 |
| todos $\neq0$ | ≤ 16 |
El PUMA 560 tiene **8**.

---

## 8. Métodos numéricos
- Iterativos, necesitan una **estimación inicial**, convergen a **una** solución (local), más lentos.
- **Cómo funciona el más común (Newton con el Jacobiano)**: arranco en $q_0$; calculo el error entre la pose deseada y la directa $x_d-f(q_k)$; como para cambios chicos $\Delta x\approx J\,\Delta q$ ([[T04 Jacobiano velocidades y fuerzas|T04]]), corrijo $q_{k+1}=q_k+J^{-1}(q_k)\,\big(x_d-f(q_k)\big)$ y repito hasta que el error es chico. Si $J$ no es cuadrada o está cerca de una singularidad, se usa la pseudoinversa.
- **Definición formal**: un robot es *resoluble* si hay un algoritmo que encuentra **todas** las soluciones. Un iterativo como el de arriba da una sola, así que por sí solo no alcanza para esa definición.
- **Forma cerrada** = expresiones analíticas, o un polinomio de grado ≤ 4.

En el [[TP Final explicado|TP Final]] se usó `robot.ikine(T, 'q0', q_anterior)` (numérico, del toolbox) **partiendo de la solución del punto anterior**: así converge a la solución "más cercana" y la trayectoria no salta de codo arriba a codo abajo. En el robot real, antes de mover se le pregunta al controlador del Dobot con `InverseKin` si cada punto tiene solución.

## 9. Ejercicio resuelto
**Enunciado.** RR planar con $l_1=l_2=1$ m. Encontrar todas las configuraciones que llevan la punta a $(x,y)=(0{,}866;\;1{,}5)$ m.

**Paso 0 — ¿hay solución?** Distancia al origen: $\sqrt{0{,}866^2+1{,}5^2}=\sqrt{0{,}75+2{,}25}=\sqrt3=1{,}732$ m. Está entre $|l_1-l_2|=0$ y $l_1+l_2=2$ → dentro del anillo. ✔

**Paso 1 — $\theta_2$:**
$$
c_2=\frac{x^2+y^2-l_1^2-l_2^2}{2l_1l_2}=\frac{3-1-1}{2}=0{,}5\quad\Rightarrow\quad s_2=\pm0{,}866\quad\Rightarrow\quad\theta_2=\pm60^\circ
$$
**Paso 2 — $\theta_1$ para cada una.** $\operatorname{atan2}(y,x)=\operatorname{atan2}(1{,}5;\,0{,}866)=60^\circ$ (ángulo de la diagonal).
- Codo con $\theta_2=+60^\circ$: $\operatorname{atan2}(l_2s_2,\,l_1+l_2c_2)=\operatorname{atan2}(0{,}866;\,1{,}5)=30^\circ$ → $\theta_1=60^\circ-30^\circ=30^\circ$.
- Codo con $\theta_2=-60^\circ$: $\operatorname{atan2}(-0{,}866;\,1{,}5)=-30^\circ$ → $\theta_1=60^\circ+30^\circ=90^\circ$.

**Paso 3 — verificar con la directa.**
- $(30^\circ,60^\circ)$: $x=c_{30}+c_{90}=0{,}866$, $y=s_{30}+s_{90}=1{,}5$. ✔ (es el ejercicio de T02 al revés)
- $(90^\circ,-60^\circ)$: $x=c_{90}+c_{30}=0{,}866$, $y=s_{90}+s_{30}=1{,}5$. ✔

Dos soluciones: los dos codos, simétricos respecto de la diagonal. En un robot real se elige la más cercana a la configuración actual.

> [!example]- Preguntas de examen típicas
> 1. Resolver la inversa del RR / RRR planar (algebraico y geométrico).
> 2. Dibujar el espacio de trabajo alcanzable y diestro (con y sin límites).
> 3. ¿Qué es la condición de Pieper y por qué permite forma cerrada?
> 4. ¿Por qué un numérico puede "perder" soluciones?
> Ejercicios recomendados en el cronograma: Craig cap. 4: 1, 2, 3, 4, 8, 13, 14, 18, 20.
