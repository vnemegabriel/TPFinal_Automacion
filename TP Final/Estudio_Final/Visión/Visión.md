# Histogramas y tipos de funciones
> Funciones de MATLAB y códigos de clase: [[vision_funciones]] · Cómo encarar un problema: [[la_receta]] · Práctica: [[practica_dados]]

Una **imagen** es una cuadrícula de pixeles que difieren en color e intensidad.
La apariencia de cada pixel está definida por 3 números que indican la intensidad del color base RGB sobre el pixel.
Usamos en el curso 2 formatos:
uint8 -> Número entero entre 0 y 255
double -> Número en doble precisión entre 0 y 1

## Funciones 
#### Histograma
> Código: [[vision_funciones#9. Funciones propias de Rodolfo|Funciones propias de Rodolfo]]

Forma sencilla de conocer la distribución de una imagen, mostrándonos la cantidad de pixeles para cada intensidad.
Los valles, picos y la concentración de pixeles me habla del contraste en la imagen. 
Un histograma **sano** debe tener baja concentración de pixeles cerca del 0 y el 255.
En criollo: si todos los pixeles se amontonan en una zona angosta, la imagen tiene poco contraste (lavada o muy oscura). Si se pegan a los extremos, hay zonas "quemadas" o negras donde ya se perdió información. Un histograma con **dos picos separados por un valle** (bimodal) es buena noticia: suele ser objeto contra fondo, y es fácil elegir un umbral en el valle (ver **Otsu** más abajo).
### Función monádica
![[Screenshot From 2026-11-14 12-47-15 (Edited).png]]
Genera una imagen nueva donde cada pixel de salida depende **solo del pixel de entrada en esa misma posición**: $O[u,v] = f(I[u,v])$. No mira vecinos ni otras imágenes, es una tabla de conversión intensidad → intensidad.
#### Función threshold
> Código: [[vision_funciones#3. Umbral y contraste|Umbral y contraste]]

A cada pixel le aplico una función escalón que actúa como filtro y me genera una imagen de 0s y 1s. 
$$
O[u,v]=\begin{cases}1 & I[u,v] > t\\ 0 & \text{si no}\end{cases}
$$
Es el paso típico para separar objeto de fondo. El problema es elegir $t$: a ojo (`ithresh`) o automático (**Otsu**, **Niblack**).
#### Normalización de histograma
> Código: [[vision_funciones#3. Umbral y contraste|Umbral y contraste]]

Aplico una dispersión del histograma generando mejor contraste en la imagen (aplico **proyección normalizada**, y paso de valores absolutos a relativos).
La función $f(x)$ que uso para transformar cada intensidad es el **histograma acumulado**, normalizado para que llegue a 1. Intuición: las intensidades que tienen muchos pixeles "ocupan más lugar" en la salida, y las que casi no aparecen se comprimen. El resultado es un histograma más parejo a lo largo de todo el rango, o sea más contraste. En MATLAB: `inormhist(im)`.
#### Corrección gamma
$$
O = I^{\gamma}
$$
(con $I$ entre 0 y 1, por eso se usa `double`). Si $\gamma<1$ la imagen se aclara (levanta las sombras); si $\gamma>1$ se oscurece. Es útil porque la cámara y el ojo no responden linealmente a la luz, y las operaciones lineales (promedios, convoluciones) suponen intensidad lineal.

### Función diádica
> Código: [[vision_funciones#8. Video|Video]] · [[vision_funciones#9. Funciones propias de Rodolfo|Funciones propias de Rodolfo]]

![[Screenshot From 2026-11-14 12-57-39.png]]
Genera una imagen a partir de **dos imágenes**, pixel a pixel: $O[u,v]=f(I_1[u,v],I_2[u,v])$.
#### Mask
> Código: [[vision_funciones#10. Cómo manipular fotos en MATLAB|Cómo manipular fotos en MATLAB]]

Usada con pantalla verde. Una imagen es la máscara (1 donde quiero conservar, 0 donde quiero descartar) y la otra la foto. Multiplicando pixel a pixel, lo que queda en 0 desaparece. Con pantalla verde: detecto qué pixeles son "verde" para armar la máscara y en esas posiciones pongo el pixel de otra imagen (el fondo nuevo).
#### Escala de grises
> Código: [[vision_funciones#1. Cargar y convertir imágenes|Cargar y convertir imágenes]]

GSI =  0.3RI + 0.59GI + 0.11BI (combino tres versiones de mi imagen en rojo verde y azul)
Los pesos suman 1 (0.3 + 0.59 + 0.11), así que el gris queda en el mismo rango. El verde pesa más porque el ojo es más sensible a ese color. Es diádica en el sentido de que combina varias capas, y se aplica sobre imágenes de intensidad lineal. Casi todo lo que sigue (bordes, Hough, umbrales) trabaja sobre **una sola capa** de gris.
# Funciones espaciales
![[Screenshot From 2026-11-14 13-01-12.png]]
El pixel de salida se calcula en función de los valores de **un vecindario** del pixel de entrada (acá, una ventana cuadrada). Es lo que permite filtrar ruido, detectar bordes, etc., porque ahora sí "miro a los costados".
## Kernel
![[Pasted image 20261115125457.png]]
Matriz de pesos de (n,m) definida por la función espacial
Su tamaño y sus valores dependen de lo que quiera hacer: todos unos y divididos por $n^2$ promedia, valores positivos y negativos derivan, etc. Lo intuitivo: el kernel es una "ventanita" que se desliza por la imagen, en cada posición multiplica pixel por peso y suma todo.
## Convolución
> Código: [[vision_funciones#4. Kernels y convolución|Kernels y convolución]]

$$
	\mathcal{O}[u,v] = \sum_{(i,j)\in\mathcal{W}} \mathcal{I} [u+i,v+j]\mathcal{K}[i,j]           \quad\forall(u,v)\in\mathcal{I}
	\newline
	\mathcal{O}=\mathcal{K}\otimes\mathcal{I}
$$
K: kernel
En matlab:
```matlab
O = iconv(K,I);
```
(En los scripts de la cursada la llamada aparece como `iconv(im,K)`: ojo con el orden al escribirla.)
Es un operador **lineal**. Propiedades que usamos: es conmutativa, asociativa (clave para los kernels de doble efecto) y distribuye sobre la suma. Es lo mismo aplicarla en cualquier lugar de la imagen (invariante a traslaciones).
>Como me manejo en un **borde**?
En los pixeles del borde, la ventana se sale de la imagen y le faltan vecinos. Las opciones habituales son rellenar con ceros (lo más simple, pero oscurece/ensucia el borde), repetir o reflejar los pixeles del borde, o descartar esos pixeles y devolver una imagen más chica. Siempre queda un pequeño efecto de borde en un margen de la mitad del kernel, así que conviene no sacar conclusiones de esa franja.

### Filtrado por convolución
Eliminación del ruido en la imagen. Si usamos el **kernel promediador**.
$$
1/9 \begin{bmatrix} 1 & 1 & 1 \\ 1 & 1 & 1 \\1 & 1 & 1 
\end{bmatrix}

$$
Suaviza tanto contraste como ruido. Tiene efectos secundarios como el 'ringing' (líneas horizontales y verticales), ya que no ponderamos ningun pixel por sobre otro: un pixel lejano influye igual que uno vecino.


Un kernel más util es el **gaussiano**, ya que da más peso al pixel central del kernel que al resto
$$
\mathcal{G}(u,v)=\frac{1}{2\pi\sigma^2}e^{-(u^2+v^2)/(2\sigma^2)}
$$
En matlab:
```matlab
K = kgauss(sigma);
size(K) = (w,w)
```
Regla general (1%) : 3 . sigma = h // 2 .h + 1 = w
Se corta el kernel a 3σ porque más allá de eso el peso de la gaussiana es menor al 1%. Ejemplo: σ = 1 → h = 3 → w = 2·3+1 = 7, o sea un kernel de 7×7. Más σ = más suavizado (y kernel más grande, más costo). Propiedad útil: se puede aplicar como dos pasadas 1D en vez de una 2D.

### Filtros no lineales
En matlab:
```matlab
irank(spotty,5,1);
```
Ordeno de mayor a menor y tomo el 5 valor de ese rango, para filtrar ruido sin mezclarlo con la imagen
En `irank(im, 5, 1)` el `1` define la ventana (3×3 = 9 vecinos) y el `5` es la posición dentro de los 9 ordenados: el del medio, o sea la **mediana**. Sirve contra el ruido *salt and pepper* (pixeles aislados en 0 o 1, de amplitud enorme): un promedio los "desparrama" por los vecinos, mientras que la mediana simplemente los descarta porque quedan en los extremos del orden. Es **no lineal**, no se puede escribir como convolución.

### Detección de bordes
> Código: [[vision_funciones#4. Kernels y convolución|Kernels y convolución]]

Puedo calcular la derivada de la intensidad para detectar cambios en la imagen. 
Un borde es un lugar donde la intensidad cambia rápido, así que la derivada es grande ahí y casi cero en zonas parejas.
Usando números naturales (dominio discreto) puedo usar restas o diferencias simétricas
$$
	p'[v] = 0.5 * (p[v+1]-p[v-1]) \rightarrow \mathcal{K}=(-0.5,0,0.5)
$$
Si traspongo el **kernel de Sobel** tengo los bordes en vertical
Para ser más precisa: el kernel $K$ deriva en dirección horizontal (resalta bordes verticales) y $K^T$ deriva en dirección vertical (resalta bordes horizontales). Cada uno da una imagen con valores positivos y negativos (según el borde sea de claro a oscuro o al revés). Para tener un solo mapa de bordes combino ambas con la **magnitud del gradiente**, elemento a elemento:
$$
|\nabla I| = \sqrt{I_h^2 + I_v^2}
$$
Este método es muy sensible al ruido: derivar amplifica los saltos, también los falsos. Por eso conviene filtrar antes (siguiente sección). El Sobel real (`ksobel()`) ya incluye algo de suavizado: deriva en una dirección y promedia en la otra.

### Kernels doble efecto

Usando **propiedad asociativa de la convolución**:
$$
\nabla\mathcal{I} = \mathcal{D}\otimes(\mathcal{G}(\sigma)\otimes\mathcal{I}) = (\mathcal{D}\otimes\mathcal{G}(\sigma))\otimes\mathcal{I}
$$
En vez de aplicar un kernel derivativo sobre una imagen filtrada, usamos una matriz derivativa sobre un kernel de filtro, y aplicamos su resultado a la imagen.


![[Pasted image 20261115132306.png]]
Esto es la **derivada del gaussiano (DoG)**: un solo kernel que suaviza y deriva a la vez. Me ahorra una convolución completa sobre la imagen, porque primero combino los dos kernels (que son chicos) y recién después uso el resultado sobre la imagen.
Una alternativa para buscar gradientes de intensidad altos es usar la segunda derivada y calcular su cero, para lo cual usamos el operador de Laplace ($\nabla^2$). Combinando con el gaussiano:
![[Pasted image 20261115132616.png]]
Este es el operador de **Marr-Hildreth**, o Laplaciano del Gaussiano (LoG, `klog()`). La idea: en un borde la segunda derivada cruza por cero (pasa de positiva a negativa), así que los bordes están donde el resultado cambia de signo. Suavizo primero con el gaussiano porque la segunda derivada es todavía más sensible al ruido que la primera.

![[Pasted image 20261115132350.png]]

### Comparación
> Código: [[vision_funciones#7. Template matching|Template matching]]

Usamos técnicas de 'Template Matching' para comparar el grado de similitud entre dos imágenes.
La idea es un sello: tomo un recorte chico (el **template** $T$), lo deslizo por toda la imagen $I$ y en cada posición comparo $T$ con la ventana $W$ que queda debajo. El resultado es una imagen de salida $O$ donde cada pixel dice qué tan parecido es el template a la zona centrada ahí. En MATLAB: `isimilarity(T, I)`.
Las tres medidas que vimos:
- **SAD** (suma de diferencias absolutas): $\sum|T-W|$. Da 0 si son idénticos y crece cuanto más difieren. Cuesta interpretar el valor sin compararlo con el resto, y es sensible a cambios generales de brillo.
- **Correlación cruzada normalizada (NCC)**: da valores entre -1 y 1, con 1 para zonas idénticas. Tolera cambios proporcionales de intensidad.
- **Índice Z (ZNCC)**: a cada imagen le resta su media antes de correlacionar, así también elimina el *offset* de brillo.
![[Pasted image 20261115132729.png]]

![[Pasted image 20261115132750.png]]
**Limitaciones**: todos estos métodos fallan si el objeto cambia de tamaño, se rota o se ve con otra perspectiva. Además el template es cuadrado pero el objeto no necesariamente, así que también estoy comparando parte del fondo. Para elegir qué picos del mapa son detecciones reales uso un umbral de similitud, la diferencia entre candidatos, o información del problema (posición de la cámara, movimiento esperado). Los picos se buscan con `peak2`.

# Forma y momentos
## Morfología
> Código: [[vision_funciones#12. Recetas por tipo de análisis|Recetas por tipo de análisis]]

Operador espacial **no lineal**, que trabaja con "formas": en cada pixel miro el vecindario que define el **elemento estructural** $S$ (un cuadrado, un círculo, etc.) y me quedo con el mínimo o el máximo.
![[Pasted image 20261115153244.png]]
### Erosión
Busca el **valor mínimo** dentro de $S$ centrado en el pixel de interés. En una imagen binaria: un pixel queda en 1 solo si $S$ entra completo dentro de la figura. Resultado: las figuras se **achican**, desaparecen las más chicas que $S$ y se rompen las uniones finas.
![[Pasted image 20261115153327.png]]
En criollo, si el cuadrado S agarra el rectángulo blanco a la derecha, como en ningún momento agarra solo blanco, si no que agarra blanco y gris, el output de la morfología es gris para todo pixel que antes correspondía a ese rectángulo.

### Dilatación
Operación opuesta: busca el **valor máximo** dentro de $S$. En una imagen binaria, un pixel queda en 1 si $S$ toca aunque sea un pixel de la figura. Las figuras **crecen**, se tapan agujeros chicos y se pueden unir figuras cercanas.
![[Pasted image 20261115153719.png]]


Erosionar y dilatar por separado deforma el tamaño de las figuras, pero combinadas se compensan: la figura vuelve a su tamaño aproximado y solo cambia lo que era más chico que $S$.
Las **operaciones de apertura** (`iopen`) limpian el ruido externo (formas menores al elemento estructural) al aplicar primero erosión y luego dilatación. Las **operaciones de cierre** (`iclose`, primero dilatación y luego erosión) eliminan el ruido interno e incluso pueden conectar elementos del espacio.
![[Pasted image 20261115154129.png]]
![[Pasted image 20261115154044.png]]

#### Aplicaciones
- Filtrado de ruido
![[Pasted image 20261115154217.png]]
De **a** a **b** hago op. de cierre, de **b** a **c** hago op. de apertura para eliminar ruido externo

- **Hit or miss**: busca un patrón exacto de pixeles en 1 y en 0 a la vez (por ejemplo una esquina o un punto aislado), combinando erosiones.
- **Detección de bordes** (resto imagenes luego de ops.): por ejemplo, imagen original menos su erosión deja solo el contorno de las figuras, porque el interior se "come" y el borde sobrevive.

### Modificación de tamaño: Sampling

Reduzco tamaño de imagen "salteandome" pixeles (por ejemplo, me quedo con 1 de cada 2). Se hace para achicar el peso de la imagen. Trae como problema el **aliasing**: el ruido y los detalles finos, que varían más rápido de lo que mi nueva grilla puede registrar, aparecen como patrones falsos (como las ruedas que parecen girar al revés en una película). Se arregla **filtrando con un pasabajos (gaussiano) antes de samplear**, así elimino esos detalles antes de que me engañen.

![[Pasted image 20261115154707.png]]
![[Pasted image 20261115154753.png]]
### Modificación generalizada: Warping
> Código: [[vision_funciones#6. Geometría y homografía|Geometría y homografía]]

Modifica posición, tamaño e inclinación. En vez de cambiar el **valor** de los pixeles, cambia sus **coordenadas** $(u,v)$ con una función de transformación. Como las posiciones nuevas casi nunca caen justo sobre un pixel, se interpola, y por eso a veces aparecen grises que obligan a volver a umbralizar. Casos típicos: traslación, rotación, escala, y la **homografía** (`homography` + `homwarp`) para "enderezar" un plano visto en perspectiva.
![[Pasted image 20261115154823.png]]
![[Pasted image 20261115154839.png]]

#### Homografía
> Código: [[vision_funciones#6.0 Para el parcial - de las rectas al cartel enderezado|cadena completa Hough → homografía]]

**Qué es:** una matriz $H$ de 3×3 que lleva los puntos de **un plano** visto desde un lugar a ese mismo plano visto desde otro lugar. Sirve para "enderezar" algo plano que la cámara ve en perspectiva: un cartel, una hoja, una pantalla, el piso.

**Cómo transforma un punto:** se trabaja en **coordenadas homogéneas** (se agrega un 1 al final del punto):
$$
\begin{bmatrix} \tilde u' \\ \tilde v' \\ w \end{bmatrix} = H \begin{bmatrix} u \\ v \\ 1 \end{bmatrix}, \qquad u' = \frac{\tilde u'}{w},\quad v' = \frac{\tilde v'}{w}
$$
Esa **división por $w$** es lo que permite la perspectiva: dos lados paralelos del cartel, que en la foto se juntan hacia el fondo, vuelven a quedar paralelos. Una rotación o una escala no pueden hacer eso; la homografía sí.

**Por qué hacen falta 4 puntos:** $H$ tiene 9 números, pero si la multiplicás toda por una constante da el mismo resultado (se cancela al dividir por $w$). Quedan **8 incógnitas**. Cada punto que sé "de dónde viene y adónde va" da **2 ecuaciones** (una para $u$ y otra para $v$). Entonces: 4 puntos × 2 = 8 ecuaciones → alcanza justo. Con más puntos se ajusta por mínimos cuadrados (más robusto al error).

**Condiciones:**
- Los puntos tienen que estar **en un mismo plano** del mundo. Las 4 esquinas de un cartel sí; puntos de distintas caras de un dado, no (por eso un dado entero no se puede enderezar con una sola homografía, pero **cada cara** sí).
- La esquina $i$ de origen tiene que corresponder a la esquina $i$ de destino. Si el orden no coincide, el resultado sale espejado, girado o retorcido.
- No puede haber 3 de los 4 puntos alineados.

**Qué hace `homwarp` con la imagen:** para cada pixel de la imagen de salida, usa $H^{-1}$ para preguntar "¿de qué lugar de la foto original vengo?". Ese lugar casi nunca cae justo en un pixel, así que **interpola** entre los vecinos: por eso aparecen grises y una imagen binaria hay que volver a umbralizarla. Lo que cae fuera de la foto original queda en `NaN`.

**Analogía:** es como tener una foto de un póster pegado en una pared, tomada de costado. La homografía es "estirar la foto de las 4 puntas" hasta que el póster quede rectangular, como si lo hubieras fotografiado de frente.

## Momentos
> Código: [[vision_funciones#13. Blobs|Blobs]]


Nos interesa la discretización de figuras para reducir el número de datos que damos a nuestro robot sin perder información.
Una imagen son más de 1000 datos y un manipulador solo puede recibir unos pocos en su lazo de control. Los momentos resumen una figura en pocos números, con equivalencia directa con el cálculo de momentos de una figura plana en mecánica: área, centro de masa, inercia. Se trabaja con imágenes lógicas (0/1).
$$
M_{pq} = \sum u^pv^q I[u,v] 
$$
Matlab: Mpq = mpq(im,p,q)
### Momento de orden cero (p = q = 0)
$$
M_{00} = \sum u^0v^0 I[u,v] = Area 
$$
En imagenes de tipo lógico, la suma de los pixeles me va a dar la cantidad de pixeles ocupados, equivalente al área de la imagen.
### Momento de orden uno (p = 1,q = 0 o p = 0, q =1)
$$
M_{10} = \sum u^1v^0 I[u,v] ; M_{01} = \sum u^0v^1 I[u,v] 
\newline \textbf{Centroides}
\newline
U_c = M_{10}/M_{00}, 
V_c = M_{01}/M_{00}
$$
Es exactamente el centro de masa de la figura, tomando cada pixel encendido como una masa unitaria.
### Momentos de segundo orden
Si calculo los momentos **respecto del centroide** (momentos centrales) $\mu_{20},\mu_{02},\mu_{11}$, obtengo la matriz de inercia de la figura. De ahí salen la orientación y la elipse equivalente de cada blob (ver más abajo).
# Segregación, Blobs y detección de líneas
## Segregación
> Código: [[vision_funciones#13. Blobs|Blobs]] · Cuándo usar blobs: [[la_receta]]

Proceso de partición de la imagen en sectores relevantes. Tiene tres etapas: **clasificación** (qué tipos de sector hay), **segmentación** (qué pixeles conectados forman un mismo objeto) y **descripción** (caracterizar cada objeto: área, forma, orientación).
### Clasificación C=n
Tipos posibles de sectores. Usualmente $C=2$: objeto o fondo.

#### Thresholding (C=2)
![[Pasted image 20261115155849.png]]
![[Pasted image 20261115155927.png]]

#### Método de Otsu
> Código: [[vision_funciones#13. Blobs|Blobs]]

![[Pasted image 20261115160048.png]]

otsu(im) me da el valor óptimo que me maximiza la dispersión.
Buscamos el umbral que parte los pixeles en dos grupos con la **varianza dentro de cada grupo lo más chica posible**, que es lo mismo que la **varianza entre grupos lo más grande posible**. Intuición: dos grupos compactos y bien separados. Usa solo el histograma. Funciona bien con histogramas bimodales y mal si la iluminación no es pareja en la imagen. `t = otsu(im);`
![[Pasted image 20261115160141.png]]

#### Método de Niblack
> Código: [[vision_funciones#13. Blobs|Blobs]]

Especie de Otsu localizado
Cuando la iluminación no es pareja, un único umbral global no sirve. Niblack calcula un umbral **distinto para cada pixel** usando la media $m$ y el desvío $\sigma$ de una ventana $W$ alrededor suyo, algo del estilo $T=m+k\sigma$ con $k$ una constante que se ajusta. Así el umbral "sigue" la iluminación local. (Otra alternativa vista: **MSER**, regiones extremas máximamente estables.)
![[Pasted image 20261115160216.png]]
### Segmentación
> Código: [[vision_funciones#13. Blobs|Blobs]]

Detectar conexión entre pixeles sucesivos de una misma clase
Recorre la imagen mirando si un pixel está conectado con sus vecinos (de 4 o de 8 direcciones) y le asigna a cada grupo conectado una etiqueta distinta. En MATLAB: `ilabel(im)`.

![[Pasted image 20261115160256.png]]

### Blobs
> Código: [[vision_funciones#13. Blobs|Blobs]] · Ejemplo resuelto: [[practica_dados]]

A cada grupo producto de la segmentación lo llamamos BLOB, y los caracterizamos por:
- Área y centroide (ver **momentos**): $M_{00}$ y $(M_{10}/M_{00},\ M_{01}/M_{00})$
- Jerarquía: relación de contención entre blobs. Un blob puede tener "hijos" (los agujeros o figuras que tiene adentro) y un "padre" (el blob que lo contiene).
![[Pasted image 20261115160440.png]]

- Orientación
Usando elipses podemos encontrar la orientación de cada BLOB respecto de la orientación global
![[Pasted image 20261115160610.png]]
Los $\lambda$ son los autovalores de la matriz de inercia del BLOB
$$
J=\begin{bmatrix}\mu_{20} & \mu_{11}\\ \mu_{11} & \mu_{02}\end{bmatrix}
$$
Intuición: reemplazo el blob por la **elipse que tiene la misma inercia**. Los semiejes salen de los autovalores (el mayor es $a$, el menor es $b$; en la convención de Corke $a = 2\sqrt{\lambda_1/m_{00}}$, $b=2\sqrt{\lambda_2/m_{00}}$) y la **orientación** es el ángulo del autovector del autovalor mayor: hacia dónde está "estirado" el blob.

- Relación de aspecto $r=b/a$ (1 si es redondo, tiende a 0 si es alargado)
- Morfología (complejidad de la figura) $\rho = 4\pi m_{00}/{perím}^2$. Vale 1 para un círculo y $\pi/4$ para un cuadrado: cuanto menor, más complicado es el contorno. Solo es útil si la figura es simple.

#### IBLOBS
![[Pasted image 20261115160840.png]]
La función `iblobs` de Corke hace la segmentación y la descripción de una: devuelve, para cada blob, su área, centroide, orientación, relación de aspecto, perímetro, etc.
## Detección de líneas
> Código: [[vision_funciones#5. Detección de rectas con Hough|Detección de rectas con Hough]] · Cuándo usar líneas: [[la_receta]]

Detectar bordes no alcanza: no me dice cuáles bordes son importantes para mi aplicación. En entornos urbanos hay muchísimas rectas (edificios, vías, carteles), así que detectar **líneas** me ayuda a resaltar los bordes de objetos de interés y a descartar los del fondo.

### Transformación de Hough
> Código: [[vision_funciones#5. Detección de rectas con Hough|Detección de rectas con Hough]] · [[vision_funciones#9. Funciones propias de Rodolfo|Funciones propias de Rodolfo]]

Genera una matriz de "votos" para decidir cuáles son las rectas más relevantes de la imagen (que tiene que ser una imagen binaria de bordes).
1. **Parametrizo la recta** con dos números: $\rho = u\cos\theta + v\sin\theta$, donde $\rho$ es la distancia de la recta al origen y $\theta$ el ángulo de su perpendicular. (Así evito la pendiente infinita de las rectas verticales.)
2. **Discretizo** $\theta$ (por ejemplo de $-\pi/2$ a $\pi/2$) y $\rho$ (de $\rho_{min}$ a $\rho_{max}$): armo una grilla que es la matriz de votos, el **acumulador**. El paso de la grilla depende de la aplicación.
3. **Voto**: cada pixel de borde vota por todas las rectas $(\rho,\theta)$ que podrían pasar por él (en el espacio de parámetros es una curva sinusoidal). Si muchos pixeles están sobre una misma recta, todos esos votos coinciden en una misma celda.
4. **Elijo los picos** del acumulador (con `mesh` se ven como montes): cada pico es una recta real. Como una recta genera varios picos pegados, hay que suprimir vecinos de cada pico.
5. **Resalto** el resultado: dibujo las rectas calculadas o filtro la imagen para ver solo los pixeles encendidos que están sobre ellas.
Puede hacer falta post-procesar: eliminar rectas duplicadas, o exigir una cantidad mínima de pixeles (y de pixeles seguidos) para aceptar una recta. En MATLAB: `Hough(im)` con `suppress` y `houghThresh`.
![[Pasted image 20261115163052.png]]
![[Pasted image 20261115163140.png]]
![[Pasted image 20261115163535.png]]
![[Pasted image 20261115163614.png]]

# Visión 3D
Una cámara pasa un mundo 3D a una imagen 2D y pierde la profundidad. Para recuperarla hay **pistas monoculares** (alcanzan con una imagen) y **pistas binoculares/de movimiento** (necesitan dos puntos de vista).
### Pistas monoculares
## Oclusión 
Si un objeto tapa parcialmente a otro, el que tapa está más cerca. Da orden relativo, no distancia.
![[Pasted image 20261115163907.png]]
## Altura respecto al horizonte
Para objetos apoyados en el suelo, los que aparecen más cerca del horizonte en la imagen están más lejos.
![[Pasted image 20261115163925.png]]
## Tamaño relativo
Si sé que dos objetos son del mismo tamaño real, el que se ve más chico está más lejos.
![[Pasted image 20261115164053.png]]

## Densidad de textura
![[Pasted image 20261115164108.png]]
Mas suavidad, mas lejano el objeto: la textura (pasto, adoquines) se ve cada vez más fina y densa con la distancia, hasta volverse una superficie lisa.
## Perspectiva aérea
Los objetos lejanos se ven con menos contraste y más velados (a veces azulados) por la atmósfera entre la cámara y ellos.

![[Pasted image 20261115164141.png]]
### Pistas binoculares y de movimiento
## Disparidad binocular
Cada ojo (o cámara) ve la escena desde un punto levemente distinto, así que un mismo objeto aparece en posiciones distintas en las dos imágenes. Esa diferencia es la **disparidad**: es grande para objetos cercanos y casi nula para los lejanos.
![[Pasted image 20261115164157.png]]
## Enfoque
El ojo ajusta el cristalino para enfocar a cada distancia, y lo que está fuera de ese plano se ve desenfocado. Ese esfuerzo de acomodación, o el grado de desenfoque, informa sobre la distancia (útil a corta distancia).
## Convergencia
Para mirar un objeto cercano los dos ojos giran hacia adentro; para uno lejano, los ejes quedan casi paralelos. El ángulo entre ambos ejes da una estimación de la distancia.
## Perspectiva del movimiento
Si me desplazo, lo cercano cruza mi campo visual rápido y lo lejano lentamente (paralaje de movimiento), como cuando miro por la ventana de un tren.
![[Pasted image 20261115164214.png]]
## Visión stereo
Con dos cámaras separadas una distancia (**baseline**) $b$, y con las imágenes alineadas, la profundidad sale de la disparidad $d$ y la distancia focal $f$:
$$
Z = \frac{f\,b}{d}
$$
Disparidad grande → objeto cerca; chica → lejos. El desafío es encontrar qué pixel de una foto corresponde a cuál de la otra (el problema de correspondencia).
![[Pasted image 20261115164311.png]]
A partir del uso de **puntos clave** (puntos distintivos que se pueden reconocer en ambas fotos), ubicamos espacialmente puntos a partir de dos fotos: emparejo los puntos clave y por triangulación obtengo su posición 3D.
![[Pasted image 20261115164416.png]]
![[Pasted image 20261115164447.png]]