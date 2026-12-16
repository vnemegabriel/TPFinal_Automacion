# Funciones usadas en los códigos de Visión (`vision1.m`, `vision2.m`, `vision3.m`)

Los scripts usan tres tipos de funciones:

- **Machine Vision Toolbox de Peter Corke (MVTB)**: casi todas las que empiezan con `i` (`iread`, `idisp`, `iconv`...), más `kgauss`, `ksobel`, `klaplace`, `Hough`, `homography`, `Movie`, etc.
- **MATLAB nativo**: `imread`, `figure`, `mesh`, `find`, `input`, `size`...
- **Funciones propias de Rodolfo** (están en `Codigos_rodolfo`): `histograma`, `vermovimiento` y `generarlinea`. Para que MATLAB las encuentre, el `.m` tiene que estar en la misma carpeta que el script (o en el path).

Teoría de cada tema: [[Visión]] · Cómo elegir el método (blobs, template o líneas): [[la_receta]] · Ejemplo resuelto: [[practica_dados]].

> **Verificado contra el código del toolbox.** Lo que dice este apunte sobre las funciones de Corke está chequeado leyendo el código fuente del Machine Vision Toolbox 4 (el que instalaste). Las funciones que **necesitan el Image Processing Toolbox de MATLAB o un MEX compilado** están marcadas con ⚠️: si no tenés ninguno de los dos, dan error (`You need to compile the MEX file...`).

Para cada función: **qué hace**, **input**, **output** y **cómo se usa**. Las tres funciones propias están desglosadas línea por línea en la sección 9.

> Notación: una imagen en gris es una matriz de `alto × ancho` (filas × columnas). Una imagen color es `alto × ancho × 3` (tres "capas": R, G y B). En la teoría el pixel es `I[u,v]` con `u` = columna (horizontal) y `v` = fila (vertical), pero en MATLAB se escribe al revés: **`im(v,u)`, primero fila y después columna**. Ver [[#Indexación imagen vs. indexación matemática]].

---

## Indexación imagen vs. indexación matemática

Hay dos formas de decir dónde está un pixel, y cada función usa una u otra. Mezclarlas es el error más común: el resultado sale espejado, torcido o tira "index exceeds".

| | **Indexación imagen** | **Indexación matemática** |
|---|---|---|
| Orden | **(v, u)** = (fila, columna) | **(u, v)** = (horizontal, vertical), como (x, y) |
| Primero va... | la fila: cuánto bajo | la columna: cuánto me corro a la derecha |
| Se usa en | acceder a una **matriz** | describir un **punto** en el plano |
| Ejemplo | `im(120, 300)` → fila 120, columna 300 | `[300; 120]` → u = 300, v = 120 |

En las dos el origen está **arriba a la izquierda** y `v` **crece hacia abajo** (no como en un gráfico de matemática, donde y crece hacia arriba).

**Regla para acordarse:** si estás **adentro de una matriz** (los paréntesis después del nombre de una imagen, o algo que te devuelve filas y columnas), es indexación imagen. Si una función **recibe o devuelve puntos** (coordenadas sueltas, en vectores de 2×N), es indexación matemática.

### Qué usa cada cosa

**Indexación imagen (fila, columna):**

| Código | Cómo se lee |
|---|---|
| `im(f, c)` / `im(f, c, canal)` | Pixel en fila `f`, columna `c`. |
| `im(a:b, c:d)` | Recorte: filas `a` a `b`, columnas `c` a `d`. Ej.: `imth(129:264, 316:587)`, `warpedth(265:307, 543:569)`. |
| `size(im)` | Devuelve `[alto, ancho]` = `[filas, columnas]`. `size(im,1)` es el alto, `size(im,2)` el ancho. |
| `zeros(f, c)` / `ones(f, c)` | Crea una imagen de `f` filas y `c` columnas. |
| `[fil, col] = find(...)` | Devuelve primero filas y después columnas. |
| `histograma` | Adentro recorre `im(i,j)` con `i` = fila y `j` = columna. | **imagen** (fila, col) |
| `generarlinea` (adentro) | Pinta con `imagen(vc(i), i)`: fila `vc(i)`, columna `i`. |
| Mapa de `isimilarity`, acumulador `imlin.A` | Son matrices: se leen como `mapa(fila, columna)`. |

**Indexación matemática (u, v):**

| Código | Cómo se lee |
|---|---|
| `homography(posi, posf)` | Cada columna es un punto `[u; v]`: fila 1 = u, fila 2 = v. |
| `homwarp(H, im)` | La H trabaja con puntos `(u, v)`. La imagen que entra y la que sale son matrices normales. |
| `[valores, pos] = peak2(...)` | `pos` es `2 × N` con `[u; v]` de cada pico. |
| `Hough` (`.rho`, `.theta`, `.plot`) | Las rectas están descritas en el plano `(u, v)`. |
| Momentos `mpq`, centroide `(uc, vc)` | `M_pq = Σ u^p v^q I[u,v]`: `u` es la columna. |
| Cursor de `idisp` | Al pasar el mouse muestra `(x, y)` = `(u, v)`: primero la columna. |
| `plot(x, y)` de MATLAB | Para marcar un punto sobre una imagen: `plot(u, v, 'r*')`, o sea `plot(col, fil)`. |

**Casos mezclados (ojo):**
- `generarlinea(rho, tita, utot, vtot)`: los tamaños entran en **orden matemático** (primero el ancho, después el alto), por eso se llama con `size(im,2), size(im,1)`. Pero la imagen que devuelve es una matriz común (indexación imagen).
- `find` (imagen) → `homography` (matemática): por eso `vision3.m` los da vuelta al armar `posi`:
  ```matlab
  [fil, col] = find(bordescartel);   % imagen: fila, columna
  posi(1,:) = col;                   % fila 1 de posi = u
  posi(2,:) = fil;                   % fila 2 de posi = v
  ```

### Cómo pasar de una a otra
```matlab
% De imagen a matemática (por ejemplo, después de find)
[fil, col] = find(mascara);
puntos = [col'; fil'];          % 2 x N, cada columna es [u; v]

% De matemática a imagen (por ejemplo, después de peak2)
[val, pos] = peak2(mapa, 1, 'npeaks', 1);
u = round(pos(1));  v = round(pos(2));
valor = mapa(v, u);             % ¡fila primero!
```

**Para chequear si te equivocaste:** dibujá el punto sobre la imagen y fijate si cae donde esperabas.
```matlab
idisp(im); hold on
plot(pos(1,:), pos(2,:), 'r*')   % plot quiere (u, v)
```
Si el punto aparece en un lugar "reflejado" respecto de la diagonal, invertiste u y v.

---

## Mapa rápido

| Función | Origen | Input | Output | Indexación |
|---|---|---|---|---|
| `imread` | MATLAB | nombre de archivo | imagen `uint8` | — |
| `iread` | Corke | nombre de archivo | imagen `uint8` | — |
| `idouble` | Corke | imagen `uint8` | imagen `double` (0 a 1) | — |
| `imono` | Corke | imagen color (H×W×3) | imagen gris (H×W) | — |
| `about` | Corke | cualquier variable | nada (imprime info) | — |
| `idisp` | Corke | imagen (+ opciones) | nada (muestra figura) | cursor muestra (u, v) |
| `inormhist` | Corke | imagen gris | imagen gris con más contraste | — |
| `ithresh` | Corke | imagen gris | ventana interactiva con slider | — |
| `iconv` | Corke | imagen, kernel | imagen filtrada (mismo tamaño) | — |
| `kgauss` | Corke | sigma | kernel gaussiano (matriz cuadrada) | — |
| `ksobel` | Corke | nada | kernel Sobel 3×3 | — |
| `klaplace` | Corke | nada | kernel Laplaciano 3×3 | — |
| `Hough` | Corke | imagen binaria de bordes | objeto con las rectas | **matemática** (u, v) |
| `homography` | Corke | puntos origen (2×N), puntos destino (2×N) | matriz H 3×3 | **matemática** (u, v) |
| `homwarp` | Corke | H, imagen | imagen deformada | **matemática** (u, v) |
| `isimilarity` | Corke | template, imagen | mapa de similitud | devuelve matriz → **imagen** |
| `peak2` | Corke | mapa 2D, radio, n° de picos | valores y posiciones de los picos | devuelve **matemática** (u, v) |
| `Movie` | Corke | nombre de video | objeto video | — |
| `find` | MATLAB | matriz | filas y columnas de los elementos ≠ 0 | **imagen** (fila, col) |
| `histograma` | Rodolfo | imagen gris `uint8` | vector con el conteo de cada intensidad | **imagen** (fila, col) |
| `vermovimiento` | Rodolfo | objeto `Movie` | nada (muestra el video de diferencias) | — |
| `rot90` | MATLAB | imagen, n° de cuartos de vuelta | imagen girada 90°·n | — |
| `fliplr` / `flipud` | MATLAB | imagen | imagen espejada | — |
| `irotate` | Corke | imagen, ángulo (radianes) | imagen girada | — |
| `imrotate` | MATLAB (IPT) | imagen, ángulo (grados) | imagen girada | — |
| `ipixswitch` | Corke | máscara, imagen1, imagen2 | mezcla: 0 → imagen1, 1 → imagen2 | — |
| `otsu` | Corke | imagen gris | umbral óptimo (un número) | — |
| `niblack` | Corke | imagen, k, medio ancho de ventana | umbral **por pixel** (matriz) | — |
| `ilabel` | Corke | imagen binaria | imagen de etiquetas, n° de regiones, padres, clases | **imagen** |
| `iblobs` | Corke | imagen binaria (+ filtros) | vector de blobs (área, centroide, padre...) | centroide **matemática** (u, v) |
| `mpq` / `upq` | Corke | imagen, p, q | momento / momento central | **matemática** |
| `imoments` | Corke | imagen binaria | todos los momentos + elipse equivalente | **matemática** |
| `ierode` / `idilate` ⚠️ | Corke | imagen, elemento estructural | imagen erosionada / dilatada | — |
| `iopen` / `iclose` ⚠️ | Corke | imagen, elemento estructural | apertura / cierre | — |
| `kcircle` | Corke | radio | elemento estructural circular | — |
| `irank` ⚠️ (solo MEX) | Corke | imagen, orden, medio ancho | filtro de rango (ej. mediana) | — |
| `icanny` | Corke | imagen gris | bordes finos (Canny) | — |
| `ihist` | Corke | imagen | histograma | — |
| `istretch` | Corke | imagen | contraste estirado a 0–1 | — |
| `idecimate` | Corke | imagen, factor | imagen filtrada y achicada | — |
| `iscale` | Corke | imagen, factor | imagen escalada | — |
| `klog` / `kdog` / `kdgauss` | Corke | sigma | kernel LoG / DoG / derivada del gaussiano | — |
| `sad` / `ssd` / `zncc` | Corke | dos ventanas del mismo tamaño | un número de similitud | — |
| `generarlinea` | Rodolfo | rho, theta, ancho, alto | imagen binaria con la recta dibujada | entra **matemática** (ancho, alto), sale imagen |

---

## 1. Cargar y convertir imágenes
> Teoría: [[Visión#Escala de grises|Escala de grises]]


### `imread` (MATLAB) / `iread` (Corke)
- **Qué hace:** lee un archivo de imagen del disco y lo devuelve como matriz.
- **Input:** el nombre del archivo, entre comillas. Si no está en la carpeta actual, la ruta completa.
- **Output:** matriz `uint8` (enteros de 0 a 255). Si es color: `alto × ancho × 3`. Si es gris: `alto × ancho`.
- **Cómo se usa:**
  ```matlab
  imgen = imread('34-800x513.jpg.jpeg');   % MATLAB
  im    = iread('34-800x513.jpg.jpeg');    % Corke
  ```
- **Para qué sirve:** es el primer paso de todo. En `vision1.m` se cargan con las dos para comparar con `about` que dan lo mismo. Ojo: en los scripts de Rodolfo las rutas son de **su** PC (`C:\Users\rodol\...`); hay que cambiarlas por el nombre del archivo en tu carpeta.

### `idouble`
- **Qué hace:** convierte de `uint8` (0–255) a `double` (0–1), dividiendo por 255.
- **Input:** imagen `uint8`.
- **Output:** misma imagen, mismo tamaño, en `double` entre 0 y 1.
- **Cómo se usa:** `im = idouble(im);`
- **Para qué sirve:** con `uint8` las cuentas se **saturan**: 200 + 100 da 255 y 50 − 100 da 0 (no −50). Con `double` podés restar, elevar al cuadrado o sacar raíces sin problemas. Hace falta antes de convolucionar, derivar o restar imágenes.

### `imono`
- **Qué hace:** pasa de color a escala de grises con un promedio ponderado de los tres canales, `GSI = 0.3·R + 0.59·G + 0.11·B`.
- **Input:** imagen color (`alto × ancho × 3`).
- **Output:** imagen gris (`alto × ancho`), del mismo tipo que la entrada.
- **Cómo se usa:** `im = imono(im);`
- **Para qué sirve:** bordes, Hough, umbrales, etc. trabajan con **una sola capa**.

### `about`
- **Qué hace:** imprime en la consola el tamaño, el tipo de dato y la memoria que ocupa una variable.
- **Input:** una variable cualquiera. Se puede escribir `about im` o `about(im)`.
- **Output:** nada, solo texto en pantalla.
- **Para qué sirve:** chequear. En `vision1.m` muestra que `imread` e `iread` dan `uint8` y que `idouble` da `double`. Con `about vid` se ve que `vid` **no es el video en sí**, sino un objeto que sabe dónde está el archivo y cómo leerlo.

---

## 2. Mostrar imágenes

### `idisp`
- **Qué hace:** muestra una imagen en una figura y deja inspeccionar el valor de cada pixel con el mouse.
- **Input:** una imagen. Opcional: un modo de visualización.
- **Output:** nada (abre la figura).
- **Cómo se usa:**
  ```matlab
  idisp(im);                     % normal
  idisp(imbordeh, 'invsigned');  % imagen con valores positivos y negativos
  idisp(im - bg, 'signed');      % ídem, otra paleta (se usa en vermovimiento)
  ```
- **Para qué sirve:** después de una derivada (bordes, Laplace) o de una resta hay valores negativos. Con `'signed'` / `'invsigned'` el cero queda en un color neutro y los positivos y negativos en colores distintos, así ves para qué lado va cada cambio.

### `figure`, `close all`, `mesh`, `drawnow`
- `figure` abre una ventana nueva para que el próximo gráfico no pise el anterior.
- `close all` cierra todas las figuras.
- `mesh(Z)` dibuja una matriz como **superficie 3D**: la altura en cada punto es el valor de la matriz. En `vision3.m` se usa con `imlin.A` (acumulador de Hough) y `cerodetect` (mapa de similitud). Los **montes** son lo que buscás.
- `drawnow` fuerza a MATLAB a redibujar la figura **ya**. Sin esto, dentro de un `while` MATLAB solo dibujaría al final y no verías la animación.

---

## 3. Umbral y contraste
> Teoría: [[Visión#Histograma|Histograma]] · [[Visión#Función threshold|Función threshold]] · [[Visión#Normalización de histograma|Normalización de histograma]]


### Umbralizado con `>`
- **Qué hace:** compara cada pixel con un número. Da 1 (`true`) si es mayor y 0 (`false`) si no.
- **Input:** una imagen y un umbral.
- **Output:** imagen **lógica** del mismo tamaño.
- **Cómo se usa:**
  ```matlab
  imth = imbordenorm > 0.14;
  thlaplace = (imlaplace > 0.07) | (imlaplace < -0.07);   % | es "o"
  ```
- **Para qué sirve:** separar "lo que me interesa" del resto. Hough necesita una imagen binaria (borde / no borde).

### `ithresh`
- **Qué hace:** abre una ventana con un slider que umbraliza en vivo.
- **Input:** imagen gris.
- **Output:** la ventana interactiva (en los scripts no se guarda nada).
- **Cómo se usa:** `ithresh(imbordenorm)`
- **Para qué sirve:** elegir el umbral a ojo. De ahí sale el `0.14` de `vision3.m`, que después se escribe a mano.

### `inormhist`
- **Qué hace:** ecualiza el histograma: reparte las intensidades de forma más pareja entre 0 y 1 usando el histograma acumulado como función de transformación.
- **Input:** imagen gris.
- **Output:** imagen gris del mismo tamaño, con más contraste.
- **Cómo se usa:** `im_norm = inormhist(imgrey_d);`
- **Para qué sirve:** una foto "lavada" o muy oscura queda con más diferencia entre claros y oscuros. Está comentado en `vision1.m`.

---

## 4. Kernels y convolución
> Teoría: [[Visión#Kernel|Kernel]] · [[Visión#Convolución|Convolución]] · [[Visión#Filtrado por convolución|Filtrado por convolución]] · [[Visión#Detección de bordes|Detección de bordes]] · [[Visión#Kernels doble efecto|Kernels doble efecto]]


Un **kernel** es una pequeña matriz de pesos. La **convolución** la desliza por toda la imagen: en cada pixel multiplica los vecinos por los pesos y suma. El kernel decide qué hace la operación (promediar, derivar...).

### `iconv`
- **Qué hace:** desliza el kernel por la imagen, `O[u,v] = Σ I[u+i,v+j]·K[i,j]`. Técnicamente es una **correlación** (no da vuelta el kernel); con kernels simétricos (gaussiano, Laplaciano) da lo mismo, y con `[-1/2 0 1/2]` solo cambia el signo.
- **Input:** imagen y kernel. **El orden no importa:** `iconv` toma la matriz más chica como kernel. Las dos tienen que ser del mismo tipo (`double` con `double`). Si la imagen es color, aplica el kernel a cada capa.
- **Output:** imagen del mismo tamaño que la original (opción `'same'`, por defecto). Con `'valid'` devuelve solo los pixeles donde el kernel entra entero; con `'full'`, una imagen más grande.
- **Cómo se usa:**
  ```matlab
  im = iconv(im, kgaus);       % suavizar
  imbordeh = iconv(im, K);     % K tal cual
  imbordev = iconv(im, K');    % K traspuesto
  ```

### `kgauss`
- **Qué hace:** genera un kernel gaussiano: el pixel central pesa más y los vecinos cada vez menos.
- **Input:** sigma (cuánto suaviza).
- **Output:** matriz cuadrada de `w × w`, con `h = 3σ` y `w = 2h+1`. Con `kgauss(1)` sale de 7×7.
- **Cómo se usa:** `kgaus = kgauss(1);`
- **Para qué sirve:** suavizar el ruido antes de derivar, así no se dispara en la derivada.

### Kernel derivativo `[-1/2 0 1/2]` (`vision2.m`)
- **Qué hace:** diferencia simétrica, `p'[v] = 0.5·(p[v+1] − p[v−1])`. Resta el vecino de un lado al del otro.
- **Input / output:** lo escribís a mano y se lo pasás a `iconv`.
- **Cómo se usa:**
  ```matlab
  K = [-1/2 0 1/2];
  imbordeh = iconv(im, K);    % cambios de izquierda a derecha
  imbordev = iconv(im, K');   % cambios de arriba a abajo
  imbordenorm = ((imbordeh).^2 + (imbordev).^2).^0.5;   % magnitud del gradiente
  ```
- **Para qué sirve:** en zonas parejas da ≈ 0; donde hay un salto de brillo da un valor grande. Con `.^` (elemento a elemento) se arma `√(Gh² + Gv²)`, que es la fuerza del borde sin importar su dirección.

### `ksobel`
- **Qué hace:** devuelve el kernel de Sobel, proporcional a `[-1 0 1; -2 0 2; -1 0 1]`. Deriva en una dirección y promedia en la otra.
- **Input:** nada.
- **Output:** matriz 3×3.
- **Cómo se usa:** `K = ksobel();` y después igual que el kernel derivativo.
- **Para qué sirve:** es un "kernel de doble efecto": derivar y suavizar en un solo paso. Por eso en `vision3.m` no se usa el gaussiano antes.

### `klaplace`
- **Qué hace:** devuelve el kernel del Laplaciano, `[0 1 0; 1 -4 1; 0 1 0]` (segunda derivada).
- **Input:** nada.
- **Output:** matriz 3×3.
- **Cómo se usa:**
  ```matlab
  imlaplace = iconv(im, klaplace());
  thlaplace = (imlaplace > 0.07) | (imlaplace < -0.07);
  ```
- **Para qué sirve:** en un borde la segunda derivada pasa de positiva a negativa. Umbralizando arriba y abajo te quedás con las respuestas fuertes de ambos lados. En el script, con la imagen ya filtrada alcanza un umbral de 0.07; sin filtro hacía falta 0.2 por el ruido.

---

## 5. Detección de rectas con Hough
> Teoría: [[Visión#Transformación de Hough|Transformación de Hough]]


### `Hough`
- **Qué hace:** cada pixel de borde "vota" por todas las rectas que podrían pasar por él; las rectas con muchos votos son las reales. Cada recta queda descrita por **rho** (distancia al origen) y **theta** (ángulo).
- **Input:** imagen **binaria** de bordes.
- **Output:** un **objeto** (no una imagen) que guarda los votos y las rectas. Se usa con punto:
  ```matlab
  imlin = Hough(imthfoc);
  imlin.plot           % dibuja las rectas sobre la imagen que está en pantalla
  imlin.lines          % lista de rectas: cada una con .rho, .theta y cantidad de votos
  imlin.A              % el acumulador (matriz de votos) -> mesh(imlin.A)
  imlin.suppress = 20; % radio de supresión de picos vecinos
  imlin.houghThresh = 0.39;  % votos mínimos (fracción del pico más alto)
  ```
- **Parámetros que se tocan en `vision3.m`:**

| Parámetro | Qué controla | Valores probados |
|---|---|---|
| `suppress` | Una recta real genera varios picos pegados; se borran los vecinos de cada pico para que cuente una sola vez. Más grande = menos rectas repetidas. | 10, después 20 |
| `houghThresh` | Fracción del pico más alto que hay que superar. Más alto = solo rectas fuertes. | 0.39 |

**Recorte antes de Hough:** `imthfoc = imth(129:264, 316:587);` (filas 129 a 264, columnas 316 a 587). Así solo se analiza el cartel y no las rectas del fondo.

---

## 6. Geometría y homografía
> Teoría: [[Visión#Homografía|Homografía]]

### 6.0 Para el parcial - de las rectas al cartel enderezado
> Es lo que hace `vision3.m`. Si tenés que encontrar un plano (cartel, hoja, pantalla, mesa) y "verlo de frente", copiá esto y ajustá los números.

**La idea en una frase:** Hough encuentra los 4 lados del cartel → los cruces de esos lados son las 4 esquinas → la homografía calcula cómo deformar la foto para que esas 4 esquinas vayan a las 4 puntas de un rectángulo → `homwarp` aplica esa deformación a toda la imagen.

| Paso | Función | Entra | Sale |
|---|---|---|---|
| 1. Bordes | `ksobel` + `iconv` + umbral | foto en gris | imagen **lógica** de bordes |
| 2. Rectas | `Hough` | imagen lógica de bordes | `rho` y `theta` de cada recta |
| 3. Dibujar cada recta | `generarlinea` | `rho`, `theta`, ancho, alto | imagen lógica con **una** recta |
| 4. Esquinas | suma de las 4 imágenes `== 2` | 4 imágenes de rectas | imagen lógica con las **esquinas** |
| 5. Coordenadas | `find` (o `iblobs`) | imagen de esquinas | filas y columnas de cada esquina |
| 6. Matriz H | `homography` | esquinas en la foto (2×4) y adónde las quiero (2×4) | H (3×3) |
| 7. Enderezar | `homwarp` | H y la foto | foto enderezada |

**Por qué `== 2` da las esquinas:** cada imagen de `generarlinea` tiene una sola recta en 1. Al sumar las 4, cada pixel vale **cuántas rectas pasan por él**: 0 en el fondo, 1 sobre un lado y **2 donde se cruzan dos rectas**. Las rectas de Hough son **infinitas** (cruzan toda la imagen), así que no se ve un rectángulo sino 4 líneas largas que se cortan en 4 puntos. `find` no "busca vértices": devuelve **todos** los pixeles distintos de cero, pero después del `== 2` solo quedan los cruces.

**Código completo (versión robusta):**
```matlab
%% 1) Bordes
g   = imono(idouble(iread('cartel.jpg')));
K   = ksobel();
mag = sqrt(iconv(g, K).^2 + iconv(g, K').^2);
bordes = mag > 0.14;                         % elegido con ithresh(mag)
bordes = bordes(129:264, 316:587);           % recortar la zona del cartel

%% 2) Rectas
h = Hough(bordes);
h.suppress = 20;  h.houghThresh = 0.39;      % ajustar hasta que salgan 4
idisp(bordes); h.plot
L = h.lines;                                 % L(k).rho, L(k).theta
L = L(1:4);                                  % me quedo con las 4 más fuertes

%% 3) y 4) Dibujar las 4 rectas y quedarme con los cruces
[alto, ancho] = size(bordes);
suma = zeros(alto, ancho);
for k = 1:4
    suma = suma + generarlinea(L(k).rho, L(k).theta, ancho, alto);   % ¡ancho primero!
end
esquinas = (suma == 2);
idisp(esquinas)                              % tienen que verse 4 puntitos

%% 5) Coordenadas de las esquinas (robusto: aunque un cruce ocupe 2 o 3 pixeles)
b  = iblobs(esquinas, 'class', 1);           % cada cruce = un blob
pu = [b.uc];  pv = [b.vc];                   % centroides (u, v)  -> indexación matemática
% (versión de vision3: [fil, col] = find(esquinas); pu = col'; pv = fil';  falla si hay más de 4 pixeles)

%% 5b) Ordenarlas: sup-izq, sup-der, inf-der, inf-izq (no depender del orden de find)
ang = atan2(pv - mean(pv), pu - mean(pu));   % ángulo de cada esquina alrededor del centro
[~, o] = sort(ang);                          % con v hacia abajo: sentido horario en pantalla
posi = [pu(o); pv(o)];                       % 2x4: fila 1 = u, fila 2 = v

%% 6) Adónde las quiero: un rectángulo de 600 x 200, en el MISMO orden
W = 600;  H = 200;
posf = [1  W  W  1;                          % u: izq, der, der, izq
        1  1  H  H];                         % v: arr, arr, abj, abj
matH = homography(posi, posf);

%% 7) Enderezar
warped = homwarp(matH, double(bordes), 'full');
warped = warped > 0.5;                       % volver a binaria (interpolación + NaN afuera)
idisp(warped)
```

**Verificar antes de seguir** (dibujar las esquinas numeradas sobre la imagen):
```matlab
idisp(bordes); hold on
plot(posi(1,:), posi(2,:), 'r*', 'MarkerSize', 12)
for k = 1:4, text(posi(1,k)+5, posi(2,k), num2str(k), 'Color', 'y', 'FontSize', 14); end
```
Tienen que salir 1 = arriba-izquierda, 2 = arriba-derecha, 3 = abajo-derecha, 4 = abajo-izquierda.

**Si sale mal:**

| Síntoma | Causa | Arreglo |
|---|---|---|
| El cartel sale **espejado** | Las esquinas de `posi` y `posf` no están en el mismo orden (una va horario y la otra antihorario) | Reordenar `posf` |
| Sale **girado 90° / 180°** | El orden es el mismo sentido, pero arranca en otra esquina | Correr las columnas de `posf` (`circshift(posf, [0 1])`) |
| Sale **retorcido / aplastado** | Dos esquinas cambiadas entre sí | Mirar los números del `plot` y corregir |
| `posi = zeros(2,4)` da error de tamaño | `find` encontró más (o menos) de 4 pixeles | Usar la versión con `iblobs` |
| Salen más de 4 rectas / rectas repetidas | Hough sin ajustar | Subir `suppress` y `houghThresh`, recortar mejor |
| `generarlinea` da error con `NaN` / índice | `theta` exactamente 0 o ±90° | Ver 9.3 |
| La imagen enderezada sale enorme o vacía | Esquinas mal detectadas (puntos muy cerca o alineados) | Revisar el paso 4 con `idisp(esquinas)` |

> Teoría: [[Visión#Homografía|Homografía]]



### `find`
- **Qué hace:** busca los elementos distintos de cero.
- **Input:** una matriz (acá, la imagen lógica de intersecciones).
- **Output:** `[fil, col]`: vectores con fila y columna de cada uno. Los recorre **por columnas** (de izquierda a derecha y, dentro de cada columna, de arriba a abajo).
- **Cómo se usa:** `[fil, col] = find(bordescartel);`
- **Indexación:** **imagen** — devuelve primero la fila (v) y después la columna (u).

### `homography`
- **Qué hace:** calcula la matriz H (3×3) que lleva los puntos de un plano a otro. Necesita al menos 4 pares de puntos.
- **Input:** dos matrices de `2 × N`: la fila 1 es `u` (columna) y la fila 2 es `v` (fila). La primera son los puntos en la foto y la segunda adónde los quiero llevar.
- **Output:** matriz H de 3×3.
- **Indexación:** **matemática** — cada punto es una columna `[u; v]`.
- **Cómo se usa (`vision3.m`):**
  ```matlab
  posi = zeros(2,4);
  posi(2,:) = fil;     % fila 2 = v
  posi(1,:) = col;     % fila 1 = u
  posf = [1 1 600 600;    % u de destino
          200 1 1 200];   % v de destino
  matH = homography(posi, posf);
  ```
  `posf` son las esquinas de un rectángulo de 600×200: (1,200) abajo-izq, (1,1) arriba-izq, (600,1) arriba-der, (600,200) abajo-der.
- **Ojo con el orden:** la esquina *i* de `posi` tiene que corresponder a la esquina *i* de `posf`. Como `find` ordena por columna, el orden de `posf` está pensado para **esta** foto. Con otra imagen puede salir torcida o espejada. Además, `posi = zeros(2,4)` supone que `find` encontró exactamente 4 puntos: si dos rectas se cruzan en más de un pixel, da error.

### `homwarp`
- **Qué hace:** aplica la matriz H a toda la imagen (*warping*).
- **Input:** H, la imagen y la opción `'full'`.
- **Output:** imagen deformada. Con `'full'` no se recorta lo que cae fuera del marco original.
- **Cómo se usa:**
  ```matlab
  warped = homwarp(matH, imthfoc, 'full');
  warpedth = warped > 0.5;
  ```
- **Por qué se vuelve a umbralizar:** al deformar se interpola entre pixeles y aparecen grises. Con `> 0.5` vuelve a ser binaria.
- **Fuera de la zona deformada** `homwarp` pone `NaN` (opción `'extrapval', V` para otro valor, ej. `0`). `NaN > 0.5` da `false`, así que el umbral lo limpia solo.
- **Opciones útiles (verificadas):** `'full'`, `'extrapval', V`, `'size', [W H]` (tamaño de salida fijo), `'scale', S`.

---

## 7. Template matching
> Teoría: [[Visión#Comparación|Comparación]]


### `isimilarity`
- **Qué hace:** desliza el template por toda la imagen y en cada posición mide qué tan parecidos son.
- **Input:** el template (recorte chico) y la imagen. **Primero el template.**
- **Output:** mapa del tamaño de la imagen; cada valor indica el parecido (máximo cerca de 1 donde coinciden). Donde el template no entra (bordes) devuelve `NaN`.
- **Requisito:** el template tiene que tener **dimensiones impares** (si no: `template must have odd dimensions`).
- **Métrica:** por defecto ZNCC. Se puede cambiar: `isimilarity(T, im, @sad)` o `@ssd`. Ojo: con SAD/SSD **el mejor lugar es el mínimo**, no el máximo.
- **Cómo se usa:**
  ```matlab
  template0 = warpedth(265:307, 543:569);      % recorte de un "0"
  cerodetect = isimilarity(template0, warpedth);
  mesh(cerodetect)
  ```

### `peak2`
- **Qué hace:** busca los picos más altos de una matriz 2D.
- **Input:** la matriz y opciones: `'npeaks', N` (cuántos; **por defecto 2**) y `'scale', S` (radio de vecindad, por defecto 1). El `1` suelto que aparece en los scripts (`peak2(S, 1, ...)`) **se ignora**.
- **Output:** `[valores, posiciones]`. `posiciones` es `2 × N` con `[u; v]` (columna; fila) de cada pico (verificado en el código: hace `[y,x] = ind2sub(...)` y devuelve `[x y]'`).
- **Ojo:** un pico es un valor **mayor que sus 8 vecinos**, y **nunca** toma los bordes. Si el mapa es plano o el máximo está en el borde, devuelve **vacío**. Si solo querés el máximo, es más seguro:
  ```matlab
  [val, idx] = max(S(:));
  [v, u] = ind2sub(size(S), idx);   % indexación imagen -> fila, columna
  ```
- **Indexación:** **matemática**. Para leer el mapa en ese pico: `mapa(pos(2), pos(1))`.
- **Cómo se usa:** `[maximos, posicion] = peak2(cerodetect, 1, 'npeaks', 5)`
- **Ojo:** en el script de Rodolfo la salida se llama `max`. Eso tapa la función `max()` de MATLAB hasta que hagas `clear`. Mejor llamarla `maximos`.

---

## 8. Video
> Teoría: [[Visión#Función diádica|Función diádica]]


### `Movie`
- **Qué hace:** abre un archivo de video para leerlo cuadro a cuadro.
- **Input:** nombre del archivo de video.
- **Output:** un **objeto** video. Métodos que se usan:
  - `vid.grab()` → devuelve el siguiente cuadro como imagen. Al final del video devuelve vacío `[]`.
  - `vid.skiptoframe(n)` → salta al cuadro `n`.
- **Cómo se usa:** `vid = Movie('Capture_20180923.wmv');`

---

## 9. Funciones propias de Rodolfo
> Teoría: [[Visión#Histograma|Histograma]] · [[Visión#Función diádica|Función diádica]] · [[Visión#Transformación de Hough|Transformación de Hough]]


### 9.1 `histograma(im)`

```matlab
function hist=histograma(im)
nm=size(im);
hist=zeros(1,255);

for i=1:nm(1)
    for j=1:nm(2)
        hist(im(i,j))=hist(im(i,j))+1;
    end
end
end
```

- **Qué hace:** cuenta cuántos pixeles hay de cada intensidad. Es el histograma "a mano".
- **Input:** imagen en gris, **`uint8`** (enteros).
- **Output:** vector `1 × 255`; `hist(k)` = cantidad de pixeles con intensidad `k`.

**Línea por línea:**

| Línea | Qué hace |
|---|---|
| `nm=size(im);` | `nm(1)` = cantidad de filas (alto), `nm(2)` = cantidad de columnas (ancho). |
| `hist=zeros(1,255);` | Arma un vector de 255 "cajitas" vacías, una por intensidad. |
| `for i=1:nm(1)` / `for j=1:nm(2)` | Recorre **todos** los pixeles: fila por fila y, en cada fila, columna por columna. |
| `hist(im(i,j))=hist(im(i,j))+1;` | El truco: usa **el valor del pixel como índice**. Si el pixel vale 87, suma 1 en la cajita 87. |

**Cómo verlo:** `h = histograma(im); bar(h)`.

**Limitaciones (importante entenderlas):**
- En MATLAB los índices arrancan en 1. Si un pixel vale **0**, `hist(0)` da **error**. Por eso además hay 255 cajitas para 256 valores posibles (0 a 255).
- No sirve con `double` (0 a 1): `hist(0.34)` no es un índice válido.
- Versión corregida:
  ```matlab
  hist = zeros(1,256);
  ...
  k = double(im(i,j)) + 1;   % double() porque en uint8 255+1 se satura en 255
  hist(k) = hist(k) + 1;     % la cajita k corresponde a la intensidad k-1
  ```
- Equivalentes ya hechos: `ihist(im)` (Corke) o `imhist(im)` (MATLAB).

### 9.2 `vermovimiento(vid)`

```matlab
function vermovimiento(vid)
vid.skiptoframe(1)
bg=vid.grab();

while 1
    im=vid.grab;
    if isempty(im),break;end

    idisp(im-bg,'signed'); drawnow
    bg=im;
end
end
```

- **Qué hace:** muestra **qué cambió entre un cuadro y el siguiente**. Lo quieto da ≈ 0; lo que se mueve aparece resaltado. Es una función **diádica**: dos imágenes entran, una sale.
- **Input:** un objeto `Movie`.
- **Output:** nada; va mostrando la animación.

**Línea por línea:**

| Línea | Qué hace |
|---|---|
| `vid.skiptoframe(1)` | Rebobina al primer cuadro. |
| `bg=vid.grab();` | Lee el primer cuadro y lo guarda como "imagen anterior" (`bg` = background). |
| `while 1` | Bucle infinito; se corta adentro con `break`. |
| `im=vid.grab;` | Lee el cuadro siguiente. |
| `if isempty(im),break;end` | Si `grab` devolvió vacío, terminó el video y sale del bucle. |
| `idisp(im-bg,'signed')` | **La clave:** resta pixel a pixel el cuadro actual menos el anterior. Donde nada cambió da 0; donde algo se movió da positivo (se aclaró) o negativo (se oscureció). `'signed'` pinta los dos signos distinto. |
| `drawnow` | Fuerza a redibujar en cada vuelta, si no no se ve la animación. |
| `bg=im;` | El cuadro actual pasa a ser "el anterior" para la próxima vuelta. Así siempre comparo cuadros consecutivos. |

**Variante:** si sacás `bg=im;`, comparás siempre contra el **primer** cuadro. Eso detecta todo lo que no estaba al principio (útil con cámara fija y fondo quieto).

**Ojo:** si los cuadros vienen en `uint8`, la resta satura los negativos en 0 y solo ves la mitad. En ese caso: `idisp(idouble(im)-idouble(bg),'signed')`.

### 9.3 `generarlinea(rho, tita, utot, vtot)`

```matlab
function [imagen]=generarlinea(rho,tita,utot,vtot)
vc=zeros(1,utot);
imagen=zeros(vtot,utot);
for i=1:utot
    vc(i)=round(-i*tan(tita)+(rho/cos(tita)));
end
vc=(vc.*(vc>0)).*(vc<vtot);
vc=vc+(vc==0);
for i=1:utot
    imagen(vc(i),i)=1;
end
imagen(1,:)=zeros(1,utot);

%espejo
uc=zeros(1,vtot);
for i=1:vtot
    uc(i)=round(-(i/tan(tita))+(rho/sin(tita)));
end
uc=(uc.*(uc>0)).*(uc<utot);
uc=uc+(uc==0);
for i=1:vtot
    imagen(i,uc(i))=1;
end
imagen(:,1)=zeros(1,vtot);
end
```

> **En una frase:** Hough te da cada recta como **dos números** (`rho`, `theta`); `generarlinea` la convierte en una **imagen** del tamaño de la tuya con esa recta pintada en 1, para poder sumarla con otras y encontrar los cruces.
>
> **Verificado contra el toolbox:** el `Hough` de Corke usa `rho = v·cos(θ) + u·sin(θ)` (en `Hough.m`: `rho = y*ct + x*st`), que es exactamente la ecuación que despeja `generarlinea`. Hasta las fórmulas son las mismas que usa `LineFeature.plot` del toolbox para dibujar rectas, incluido el truco de elegir "v en función de u" o "u en función de v" según la inclinación.

- **Qué hace:** "dibuja" una recta de Hough en una imagen negra. Pasa de la recta como dos números (rho, theta) a la recta como pixeles.
- **Input:** `rho` y `tita` de la recta (salen de `imlin.lines`), `utot` = ancho (columnas) y `vtot` = alto (filas) de la imagen.
- **Output:** imagen `vtot × utot` de ceros, con 1 en los pixeles por donde pasa la recta.
- **Indexación:** mezclada — los tamaños entran en orden **matemático** (ancho, alto) pero adentro pinta con `imagen(fila, columna)`, indexación **imagen**.

**La ecuación que usa:** la función supone que la recta cumple `rho = u·sin(θ) + v·cos(θ)`. Despejando:
- `v = rho/cos(θ) − u·tan(θ)` → "dada la columna, ¿en qué fila está la recta?" (primera mitad)
- `u = rho/sin(θ) − v/tan(θ)` → "dada la fila, ¿en qué columna está?" (segunda mitad, el "espejo")

(Las convenciones de rho y theta cambian entre libros; lo importante es que la función usa la misma que devuelve el `Hough` del toolbox.)

**Primera mitad, línea por línea:**

| Línea | Qué hace |
|---|---|
| `vc=zeros(1,utot);` | Vector con una fila `v` por cada columna. |
| `imagen=zeros(vtot,utot);` | Imagen negra del tamaño pedido. |
| `for i=1:utot` ... `vc(i)=round(...)` | Para cada columna `i`, calcula la fila donde está la recta y redondea (las filas son enteras). |
| `vc=(vc.*(vc>0)).*(vc<vtot);` | **Truco de "if sin if":** `(vc>0)` y `(vc<vtot)` dan 1 o 0. Multiplicar por eso deja el valor si está dentro de la imagen y lo pone en 0 si se sale. |
| `vc=vc+(vc==0);` | Los que quedaron en 0 pasan a 1, porque `imagen(0,i)` daría error. Los puntos de afuera quedan "estacionados" en la fila 1. |
| `for i=1:utot` ... `imagen(vc(i),i)=1;` | Pinta de blanco el pixel (fila `vc(i)`, columna `i`). |
| `imagen(1,:)=zeros(1,utot);` | Borra la fila 1, así desaparecen los puntos "estacionados" que no eran parte de la recta. |

**¿Por qué el "espejo"?** Con la primera mitad hay un solo pixel por columna. Si la recta es casi vertical, entre una columna y la siguiente baja muchas filas, y quedan **huecos**. La segunda mitad hace lo mismo pero recorriendo **filas**: un pixel por fila. La unión de las dos da una recta continua con cualquier inclinación. Las líneas son las mismas con los roles de fila y columna intercambiados, y al final borra la columna 1.

**Limitación:** si `tita` vale exactamente 0 o ±π/2, hay una división por cero (`tan`, `sin` o `cos` = 0) y la función falla.

**Cómo se usa en `vision3.m`:**
```matlab
imlinea1 = generarlinea(lineas(1).rho, lineas(1).theta, size(imthfoc,2), size(imthfoc,1));
...
idisp(imthfoc.*imlinea1 + imthfoc.*imlinea2 + ...)   % 1) bordes que caen sobre cada recta
bordescartel = (imlinea1+imlinea2+imlinea3+imlinea4)==2;   % 2) esquinas
```
1. `imthfoc.*imlinea1` multiplica pixel a pixel dos imágenes binarias: es un **AND**. Queda solo el borde real que está sobre la recta.
2. Al sumar las 4 imágenes, cada pixel vale cuántas rectas pasan por él. Donde vale **2** se cruzan dos rectas: son las **esquinas** del cartel, que después van a `find` y a la homografía.

---

## 10. Cómo manipular fotos en MATLAB
> Teoría: [[Visión#Mask|Mask]] · [[Visión#Función diádica|Función diádica]] · [[Visión#Función monádica|Función monádica]]


Todo lo anterior se apoya en que una imagen es una matriz. Estas son las operaciones de base.

### Leer y escribir un pixel
```matlab
p = im(120, 300);        % gris: valor del pixel fila 120, columna 300
p = im(120, 300, :);     % color: los 3 valores R, G, B de ese pixel
im(120, 300) = 1;        % lo pongo en blanco (double) / 255 si es uint8
out(120, 300, :) = im(120, 300, :);   % copio un pixel a otra imagen
```

### Canales de color
```matlab
R = im(:,:,1);   G = im(:,:,2);   B = im(:,:,3);   % cada uno es alto × ancho
im2 = cat(3, R, G, B);                            % volver a juntarlos
```
`:` significa "todas las filas" / "todas las columnas".

### Recortar
```matlab
recorte = im(129:264, 316:587);      % filas 129 a 264, columnas 316 a 587
recorte = im(129:264, 316:587, :);   % ídem en color
```
Así se hacen `imthfoc` y `template0`.

### Tamaño
```matlab
[alto, ancho, canales] = size(im);
size(im,1)   % alto  (filas)
size(im,2)   % ancho (columnas)
```

### Operaciones pixel a pixel
| Código | Qué hace |
|---|---|
| `A + B`, `A - B` | Suma / resta pixel a pixel (mismo tamaño). |
| `A .* B` | Multiplica pixel a pixel. Con binarias funciona como **AND**. |
| `A .^ 2` | Eleva cada pixel al cuadrado. |
| `A > t` | Imagen lógica: 1 donde supera el umbral. |
| `A & B`, `A \| B`, `~A` | Y, O, NO lógicos entre imágenes binarias. |
| `A == 2` | 1 donde el pixel vale exactamente 2. |

El **punto** (`.*`, `.^`) es clave: sin punto, MATLAB hace producto de **matrices** (álgebra lineal), no pixel a pixel.

### Máscaras: elegir muchos pixeles a la vez
> Teoría: [[Visión#Mask|Mask]] · [[Visión#Función diádica|Función diádica]] · [[Visión#Thresholding (C=2)|Thresholding]]

Una **máscara** es una imagen **lógica** (`true`/`false`) del mismo alto y ancho que la imagen. Dice "estas posiciones sí, estas no". Siempre son dos pasos: **1) armar la máscara** (dónde) y **2) usarla** (qué hago ahí).

#### Paso 1: armar la máscara

| Querés marcar... | Cómo | Ejemplo |
|---|---|---|
| Lo claro / lo oscuro | Umbral sobre el gris | `mask = g > 0.5;` · `mask = g < 0.3;` |
| Con umbral automático | `otsu` | `mask = g > otsu(g);` |
| Un rango de brillo | Dos condiciones con `&` | `mask = (g > 0.3) & (g < 0.6);` |
| Un **color** | Comparar canales | Rojo: `mask = (R > 0.5) & (G < 0.3) & (B < 0.3);` · Verde: `mask = (G > R + 0.15) & (G > B + 0.15);` |
| Un **rectángulo** | Matriz de ceros + recorte en 1 | `mask = false(size(g)); mask(100:200, 300:450) = true;` |
| Un **círculo** | Distancia al centro | ver abajo |
| **Un blob** en particular | Etiquetas de `ilabel` | `[L, n] = ilabel(bw); mask = (L == 3);` |
| Los **bordes** | Magnitud del gradiente + umbral | `mask = mag > 0.1;` |
| Lo que **cambió** entre dos imágenes | Resta + umbral | `mask = abs(im2 - im1) > 0.1;` |

**Círculo** (centro `(uc, vc)`, radio `r`):
```matlab
[U, V] = meshgrid(1:size(g,2), 1:size(g,1));   % U = columna, V = fila de cada pixel
mask = (U - uc).^2 + (V - vc).^2 <= r^2;
```
`meshgrid` arma dos matrices del tamaño de la imagen: en cada pixel, `U` vale su columna y `V` su fila. Así podés escribir condiciones geométricas para todos los pixeles a la vez.

**Combinar máscaras** (lógica pixel a pixel):
```matlab
m = m1 & m2;    % en las dos (Y)
m = m1 | m2;    % en alguna (O)
m = ~m1;        % todo lo que NO es m1 (invertir)
m = m1 & ~m2;   % en m1 pero no en m2 (restar)
```

**Ver si quedó bien** (siempre):
```matlab
idisp(mask)                          % blanco = true
idisp(ipixswitch(mask, im, [1 0 0])) % pinta de rojo la máscara encima de la foto
sum(mask(:))                         % cuántos pixeles marcó
```

#### Paso 2: usar la máscara

| Querés... | Cómo |
|---|---|
| Cambiar esos pixeles | `im(mask) = 0;` (en gris) |
| Sacar sus valores | `valores = g(mask);` → vector; `mean(g(mask))` = brillo promedio de la zona |
| Borrar lo de afuera | `g2 = g .* mask;` (afuera queda 0) |
| Mezclar dos imágenes | `out = ipixswitch(mask, im1, im2);` o `out = im1 .* ~mask + im2 .* mask;` |
| Contar / medir objetos | `b = iblobs(mask);` (ver [[#13. Blobs|blobs]]) |
| Dónde están esos pixeles | `[v, u] = find(mask);` (indexación **imagen**: fila, columna) |
| Recortar a lo marcado | `[v, u] = find(mask); rec = im(min(v):max(v), min(u):max(u), :);` |

**Ojo con el color:** una máscara es `alto × ancho` (una capa) y una imagen color es `alto × ancho × 3`.
- `im .* mask` **sí funciona** (MATLAB repite la máscara en las 3 capas).
- `im(mask) = 0` **no**: en una imagen color solo toca la primera capa. Hay que hacerlo capa por capa (ver el ejemplo de abajo) o con `ipixswitch`.

#### `ipixswitch` (Corke)
- **Qué hace:** arma una imagen eligiendo, pixel a pixel, de una imagen o de la otra según la máscara.
- **Input:** `ipixswitch(mask, im1, im2)`. **Donde la máscara es 0 toma `im1`; donde es 1 toma `im2`** (verificado en el código). `im1` o `im2` también pueden ser un color: un número (gris), un vector `[R G B]` o un nombre (`'red'`).
- **Output:** la imagen combinada. Si no le pedís salida, la muestra.
- **Cómo se usa:**
  ```matlab
  out = ipixswitch(mask, foto, fondo_nuevo);   % donde mask=1 pone el fondo nuevo
  out = ipixswitch(g > 0.8, im, [1 0 0]);      % pinta de rojo lo muy claro
  ```

#### Ejemplo completo: pantalla verde (Mask diádica)
```matlab
fg = idouble(iread('persona_verde.png'));   % foto con fondo verde
bg = idouble(iread('fondo.png'));           % fondo nuevo, MISMO tamaño

R = fg(:,:,1);  G = fg(:,:,2);  B = fg(:,:,3);
mask = (G > R + 0.15) & (G > B + 0.15);     % true donde el pixel es "verde"
idisp(mask)                                  % chequear

% Opción 1: con indexado lógico, capa por capa
out = fg;
for c = 1:3
    capa  = out(:,:,c);
    fondo = bg(:,:,c);
    capa(mask) = fondo(mask);    % copio del fondo SOLO donde hay verde
    out(:,:,c) = capa;
end

% Opción 2: con la multiplicación de la teoría
out = fg .* ~mask + bg .* mask;  % ~mask conserva la persona, mask mete el fondo

% Opción 3: función de Corke
out = ipixswitch(mask, fg, bg);  % mask=0 -> fg (persona), mask=1 -> bg (fondo nuevo)

idisp(out)
```
Se usa "G mayor que R y que B" y no solo `G > 0.5` porque algo blanco también tiene mucho verde y se lo comería la máscara.

**Si la máscara sale con agujeros o puntitos:** suavizar antes de umbralizar (`iconv(g, kgauss(1))`), o limpiar con `iopen` / `iclose` ⚠️ (ver [[#12. Recetas por tipo de análisis|recetas]]), o quedarse con el blob más grande (`iblobs` + filtro por área).

### Girar y espejar

**Múltiplos de 90° (lo más simple):**
- **Qué hace:** `rot90` reacomoda los pixeles sin inventar ninguno. Es exacta: una imagen binaria sigue siendo binaria.
- **Input:** imagen (gris o color) y cuántos cuartos de vuelta (`n`). Positivo = antihorario.
- **Output:** imagen girada. Si `n` es impar, cambia de forma: `alto × ancho` pasa a `ancho × alto`.
```matlab
im2 = rot90(im);       % 90° antihorario
im2 = rot90(im, 2);    % 180°
im2 = rot90(im, -1);   % 90° horario
```

**Espejar (no es girar):**
```matlab
im2 = fliplr(im);   % izquierda <-> derecha (da vuelta las columnas)
im2 = flipud(im);   % arriba <-> abajo     (da vuelta las filas)
```

**Cualquier ángulo:**
- **Qué hace:** es un **warping** (como la homografía): mueve cada pixel a una posición nueva e interpola.
- **Input:** imagen y ángulo. **Ojo con las unidades:** `irotate` (Corke) usa **radianes**, `imrotate` (MATLAB, Image Processing Toolbox) usa **grados**.
- **Output:** imagen girada.
```matlab
im2 = irotate(im, pi/6);                    % Corke, 30° antihorario
im2 = irotate(im, pi/6, 'extrapval', 1);    % esquinas blancas en vez de negras
im2 = imrotate(im, 30);     % MATLAB, 30°
```
- **Efectos secundarios:**
  - Interpola → una imagen binaria queda con grises en los bordes. Re-umbralizar: `im2 = im2 > 0.5;`.
  - Las esquinas quedan **negras** (la imagen girada no llena el rectángulo).
  - `irotate` devuelve una imagen **del mismo tamaño** que la de entrada: lo que se sale se **pierde**. Si el objeto está cerca del borde, agregá un margen antes (ver [[practica_dados]]). Opciones: `'outsize', [W H]`, `'crop'`, `'scale', S`, `'smooth', sigma`.
  - En `irotate` un ángulo **positivo gira antihorario** (verificado en la documentación del toolbox).
  - `irotate` usa `rotz`, que viene del **Spatial Math Toolbox**: si da error de `rotz`, falta instalarlo.

### Tipos de dato: el error más común
- `uint8`: 0 a 255, **satura** (no hay negativos ni más de 255).
- `double`: 0 a 1 en imágenes, admite negativos.
- Regla: **pasá a `double` con `idouble` antes de hacer cuentas**, y usá `double()` cuando un pixel `uint8` se vaya a usar como índice o se vaya a sumar.

---

## 11. Utilidades de MATLAB que aparecen en todos

| Código | Qué hace |
|---|---|
| `clear` / `clear all` | Borra todas las variables. |
| `close all` | Cierra todas las figuras. |
| `clc` | Limpia la consola. |
| `stop = input('continuar?');` | Frena el script hasta que apretás Enter, para mirar cada figura. |
| `%%` | Divide el script en secciones que se pueden correr de a una (Ctrl+Enter). |
| `function salida = nombre(entradas)` | Así empieza un archivo de función. El archivo se tiene que llamar igual que la función. |

---

## Qué hace cada script, en una línea

- **`vision1.m`**: carga imagen y video, compara tipos con `about`, (comentado) grises → ecualización → umbral, y corre `vermovimiento` sobre el video.
- **`vision2.m`**: gaussiano → derivada horizontal y vertical → magnitud del gradiente → Laplaciano y su umbral.
- **`vision3.m`**: Sobel → umbral → Hough (con ajuste de `suppress` y `houghThresh`) → 4 rectas con `generarlinea` → esquinas → homografía → template matching del "0".

## Links que dejó Rodolfo
- Homografía planar: https://robotacademy.net.au/lesson/planar-homography/
- SIFT (puntos clave invariantes a escala y rotación, la solución a las limitaciones del template matching): https://medium.com/@deepanshut041/introduction-to-sift-scale-invariant-feature-transform-65d7f3a72d40
- Formación de imagen (citado en `vision3.m`): https://robotacademy.net.au/masterclass/the-geometry-of-image-formation

---

## 12. Recetas por tipo de análisis
> Cómo elegir entre blobs, template y líneas: [[la_receta]]


Cada receta es una cadena de pasos. La regla general: **preparar → limpiar → resaltar lo que me interesa → binarizar → extraer números**.

> Las funciones marcadas con ⓒ aparecen en las clases pero no en los scripts de Rodolfo. Ya están verificadas contra el código del toolbox; las que además tienen ⚠️ necesitan Image Processing Toolbox o MEX.

### 12.0 Preparación (va antes de casi todo)
```matlab
im = iread('foto.jpg');   % uint8, color
im = idouble(im);         % a double: las cuentas no se saturan
im = imono(im);           % a una sola capa de gris
idisp(im)                 % SIEMPRE mirar cómo quedó
```
- Si la foto es grande o hay mucho fondo, **recortá la zona de interés** antes de seguir: `im = im(f1:f2, c1:c2);`. Menos ruido y menos falsos positivos (como hace `vision3.m` antes de Hough).
- Si la foto está "lavada" o muy oscura: `im = inormhist(im);`.

### 12.1 Ver bordes (gradiente)
```matlab
im  = iconv(im, kgauss(1));          % 1) suavizar: mata el ruido
K   = [-1/2 0 1/2];                  % 2) kernel derivativo
Gh  = iconv(im, K);                  %    cambios horizontales
Gv  = iconv(im, K');                 %    cambios verticales
mag = sqrt(Gh.^2 + Gv.^2);           % 3) magnitud: fuerza del borde
ithresh(mag)                         % 4) elegir umbral a ojo
bordes = mag > 0.14;                 % 5) imagen binaria de bordes
```
- **Por qué suavizar primero:** derivar amplifica todo salto, también el ruido. Sin filtro ves "nieve" en vez de bordes.
- **Atajo:** `K = ksobel();` ya trae el suavizado incluido, así que podés saltear el paso 1 (es lo que hace `vision3.m`).
- **Sigma:** más grande = menos ruido pero bordes más gordos y se pierden detalles finos. Arrancá con 1 y probá 2.
- Para ver Gh o Gv solos: `idisp(Gh, 'invsigned')` (tienen negativos).

### 12.2 Ver bordes (Laplaciano / cruces por cero)
```matlab
im  = iconv(im, kgauss(1));          % suavizar (o todo junto: iconv(im, klog(1)) ⓒ)
L   = iconv(im, klaplace());
bordes = (L > 0.07) | (L < -0.07);   % respuesta fuerte a ambos lados del borde
```
- Es todavía **más sensible al ruido** que la primera derivada: el filtrado no es opcional. En `vision2.m` sin filtro hacía falta umbral 0.2, con filtro alcanzaba 0.07.

### 12.3 Separar objeto de fondo
```matlab
t = otsu(im);              % ⓒ umbral automático (si el histograma tiene 2 picos)
obj = im > t;              % o im < t si el objeto es más oscuro que el fondo
```
- Mirá primero el histograma: si tiene **dos montañas**, el umbral va en el valle (Otsu lo encuentra solo).
- Si la iluminación no es pareja (un lado más oscuro), un único umbral no sirve → **Niblack** ⓒ (umbral local).
- Si querés elegir vos: `ithresh(im)`.

### 12.4 Limpiar una imagen binaria (morfología)
```matlab
S = ones(3);               % elemento estructural: más grande = limpia más
obj = iclose(obj, S);      % ⓒ ⚠️ tapa agujeritos dentro del objeto
obj = iopen(obj, S);       % ⓒ ⚠️ borra puntitos sueltos de afuera
```
- Regla: **apertura borra lo que sobra afuera, cierre rellena lo que falta adentro**. El orden depende de qué ruido tenés más.
- Para sacar solo el contorno de una figura: `contorno = obj & ~ierode(obj, S);` ⓒ ⚠️ (figura menos su versión erosionada).
- **Sin morfología** (si no tenés IPT ni MEX): para cerrar huecos chicos en líneas, `iconv(g, kgauss(1))` y umbralizar un poco más alto. El gaussiano "desparrama" la tinta y las líneas quedan más gruesas (es lo que se usa en [[practica_dados]]).

### 12.5 Ruido "sal y pimienta" (pixeles sueltos blancos y negros)
```matlab
im = irank(im, 5, 1);      % ⓒ ⚠️ (solo MEX) mediana en ventana 3x3
```
- **No uses el gaussiano para esto:** promedia el ruido con los vecinos y lo desparrama. La mediana lo descarta.

### 12.6 Contar y medir objetos (blobs)
```matlab
obj = im > otsu(im);       % 1) binarizar   (12.3)
obj = iopen(obj, ones(3)); % 2) limpiar     (12.4)  ⚠️
b = iblobs(obj);           % ⓒ 3) segmentar y describir
[b.area], [b.uc], [b.vc]   % área y centroide (u, v) de cada blob
```
- Filtrá blobs por **área** para descartar basura (los muy chicos son ruido).
- Orientación (elipse equivalente), relación de aspecto y circularidad sirven para distinguir formas: círculo ≈ 1, cuadrado ≈ π/4.
- El centroide es indexación **matemática** (u, v).
- Todo el detalle en la [[#13. Blobs|sección 13]].

### 12.7 Encontrar rectas
```matlab
bordes = ...;                   % 1) imagen BINARIA de bordes (12.1)
bordes = bordes(f1:f2, c1:c2);  % 2) recortar la zona de interés
h = Hough(bordes);              % 3) votación
h.suppress = 20;                % 4) ajustar: menos rectas repetidas
h.houghThresh = 0.4;            %    menos rectas débiles
idisp(bordes); h.plot           % 5) mirar
mesh(h.A)                       %    cada monte = una recta
```
- Si salen **muchas rectas casi iguales** → subí `suppress`.
- Si salen **rectas de más** (fondo, ruido) → subí `houghThresh` o recortá mejor.
- Si **falta una recta** → bajá `houghThresh` o revisá el umbral de bordes (puede que el borde quedó cortado).

### 12.8 Encontrar un objeto conocido (template matching)
```matlab
T = im(f1:f2, c1:c2);                     % 1) recortar un ejemplo del objeto
S = isimilarity(T, im);                   % 2) mapa de parecido
mesh(S)                                   % 3) mirar los picos
[val, pos] = peak2(S, 1, 'npeaks', 5);    % 4) mejores candidatos, pos = [u; v]
idisp(im); hold on; plot(pos(1,:), pos(2,:), 'r*')   % 5) verificar
```
- Solo funciona si el objeto aparece **del mismo tamaño, sin rotar y sin perspectiva** que el template. Si la foto está en perspectiva, **enderezala primero** (12.9), como en `vision3.m`.
- Para decidir cuáles candidatos son reales: umbral de similitud (ej. `val > 0.8`) o ver qué tan separado está el mejor del segundo.

### 12.9 Enderezar un plano visto en perspectiva (homografía)
```matlab
% 1) conseguir las 4 esquinas (Hough + generarlinea + intersecciones, o a mano)
[fil, col] = find(esquinas);
posi = [col'; fil'];                      % 2) imagen → matemática
posf = [1 1 600 600; 200 1 1 200];        % 3) adónde va cada esquina (MISMO orden)
H = homography(posi, posf);
rect = homwarp(H, im, 'full');            % 4) deformar
rect = rect > 0.5;                        % 5) re-umbralizar si era binaria
```
- Lo que más falla es el **orden de las esquinas**. Si sale espejado o retorcido, cambiá el orden de `posf`.
- Truco para no depender de `find`: marcar las esquinas a mano mirando con el cursor de `idisp`, que ya te da (u, v).

### 12.10 Detectar movimiento en video
```matlab
anterior = idouble(vid.grab());
while true
    actual = vid.grab();  if isempty(actual), break; end
    actual = idouble(actual);
    dif = actual - anterior;          % diádica: resta de cuadros
    idisp(dif, 'signed'); drawnow
    mov = abs(dif) > 0.1;             % opcional: binarizar lo que se movió
    anterior = actual;
end
```
- **`idouble` antes de restar**, si no la resta en `uint8` pierde los negativos.
- Comparar contra el cuadro anterior → ves lo que se está moviendo ahora. Comparar siempre contra el **primer** cuadro → ves todo lo que apareció (cámara fija).

### 12.11 Achicar una imagen
- **Filtrá con gaussiano antes de samplear**, si no aparece aliasing (patrones falsos):
```matlab
im = iconv(im, kgauss(1));
chica = im(1:2:end, 1:2:end);   % me quedo con 1 de cada 2 filas y columnas
```

### Tips generales
- **Mirá cada paso con `idisp`** (y el `stop = input(...)` de los scripts). Casi todos los errores se ven a ojo.
- **`about` cuando algo da raro:** casi siempre es un `uint8` donde esperabas `double`, o un tamaño que no coincide.
- **Los umbrales dependen de la escala:** 0–1 en `double`, 0–255 en `uint8`. Y dependen de cada foto: los números de los scripts (0.14, 0.07, 0.39...) no son mágicos, salieron de probar con `ithresh` sobre **esa** imagen.
- **Recortar la zona de interés** es la forma más barata de mejorar cualquier resultado.
- **Fila/columna vs. (u, v):** antes de pasar puntos de una función a otra, fijate qué indexación usa cada una (ver [[#Indexación imagen vs. indexación matemática]]). Dibujar el punto con `plot(u, v, 'r*')` es el chequeo rápido.
- **Imágenes del mismo tamaño** para cualquier operación diádica (suma, resta, máscara).

---

## 13. Blobs
> Teoría: [[Visión#Segregación|Segregación]] · [[Visión#Segmentación|Segmentación]] · [[Visión#Blobs|Blobs]] · [[Visión#Momentos|Momentos]] · [[Visión#Método de Otsu|Otsu]] · [[Visión#Método de Niblack|Niblack]]
> Ejemplo resuelto: [[practica_dados]] · Cuándo usar blobs: [[la_receta]]

Un **blob** es un grupo de pixeles **conectados** de la misma clase (en una imagen binaria: cada manchita por separado, y también cada zona de fondo encerrada). El camino siempre es: **clasificar** (umbral) → **segmentar** (qué pixeles se tocan) → **describir** (números de cada blob).

> En los códigos de Rodolfo **no aparece** ninguna función de blobs (el título `VISION 4 - BLOBS` de `vision3.m` quedó de otra versión: el script es de Hough y homografía). Todo esto sale de la clase VISION 4 y del toolbox.

### 13.1 Clasificar: `otsu` y `niblack`

**`otsu`**
- **Qué hace:** calcula el umbral que separa los pixeles en dos grupos lo más compactos y separados posible (mínima varianza dentro de cada grupo).
- **Input:** imagen gris. **Output:** un número (el umbral).
- **Cómo se usa:**
  ```matlab
  t = otsu(g);
  bw = g > t;        % o g < t si lo que te interesa es lo oscuro
  ```
- **Anda bien** si el histograma tiene dos montañas (objeto y fondo). **Falla** si la iluminación es despareja.
- Ojo: en un dibujo con fondo blanco, Otsu separa **fondo** de **todo lo demás**, no necesariamente lo que querés (en el dado rotado da t ≈ 0.81: separa el fondo, pero no los puntos de las caras).

**`niblack`**
- **Qué hace:** umbral **local**: uno distinto para cada pixel, a partir de la media y el desvío de una ventana alrededor.
- **Input:** imagen, `k` (cuánto pesa el desvío, típico -0.2) y el medio ancho de la ventana `w2` (ventana de `2·w2+1`).
- **Output:** una **matriz** de umbrales del tamaño de la imagen.
- **Cómo se usa:**
  ```matlab
  T = niblack(g, -0.2, 20);
  bw = g >= T;       % se compara pixel a pixel con su propio umbral
  ```

### 13.2 Segmentar: `ilabel`
- **Qué hace:** le pone un número (etiqueta) a cada región conectada.
- **Input:** imagen binaria (o con pocas clases). Opcional: conectividad (4 por defecto, u 8).
- **Output:** `[L, n, padres, clases]`:
  - `L`: imagen del mismo tamaño donde cada pixel vale **el número de su región**.
  - `n`: cantidad de regiones.
  - `padres(i)`: etiqueta de la región que **encierra** a la región `i` (0 si toca el borde de la imagen).
  - `clases(i)`: valor de los pixeles de la región `i` (0 o 1).
- **Cómo se usa:**
  ```matlab
  [L, n] = ilabel(bw);
  idisp(L, 'colormap', 'jet')    % cada región de un color
  region3 = (L == 3);            % imagen binaria con SOLO la región 3
  ```
- `L == k` es el truco base: con eso podés medir cualquier región con MATLAB puro (`sum`, `find`, `mean`).
- **Conectividad:** con 4, dos pixeles están conectados solo si se tocan por un lado; con 8 también cuentan las diagonales. Una línea diagonal de 1 pixel con conectividad 4 queda partida en pedacitos.

### 13.3 Segmentar y describir de una: `iblobs`
- **Qué hace:** `ilabel` + calcula todo de cada región.
- **Input:** imagen binaria y filtros opcionales (verificados en el código):

| Opción | Qué hace |
|---|---|
| `'area', [A1 A2]` | solo blobs con área entre A1 y A2 |
| `'class', C` | solo blobs de clase C (1 = blanco, 0 = negro) |
| `'touch', T` | `0` = solo los que **no** tocan el borde; `1` = solo los que sí |
| `'aspect', [S1 S2]` | filtro por relación de aspecto |
| `'boundary'` | calcula el contorno y el perímetro (**necesario** para tener `circularity` y `perimeter`) |
| `'circularity', [C1 C2]` | filtro por circularidad (requiere `'boundary'`) |
| `'connect', 8` | conectividad 8 (por defecto 4) |

- **Output:** un **vector de blobs** (uno por región, **incluido el fondo**). Cada blob tiene:

| Campo | Qué es | Indexación |
|---|---|---|
| `area` | cantidad de pixeles = m00 | — |
| `uc`, `vc` | centroide | **matemática** (u, v) |
| `umin`, `umax`, `vmin`, `vmax` | caja que lo encierra (bounding box) | matemática |
| `class` | 0 o 1 (de qué color es la región) | — |
| `label` | su número de etiqueta (el de `ilabel`) | — |
| `parent` | **label** de la región que lo encierra (0 = toca el borde) | — |
| `children` | posiciones (en el vector) de los blobs que tiene adentro | — |
| `touch` | 1 si toca el borde de la imagen | — |
| `a`, `b` | semiejes de la elipse equivalente (a ≥ b) | — |
| `theta` | orientación del eje mayor (radianes) | v hacia abajo |
| `aspect` | b/a (1 = redondo, → 0 = alargado) | — |
| `circularity`, `perimeter` | solo con `'boundary'` | — |

- **Cómo se usa:**
  ```matlab
  b = iblobs(bw, 'class', 1, 'area', [100 Inf], 'touch', 0);
  numel(b)              % cuántos objetos
  b(3)                  % todo del blob 3
  A = [b.area];         % vector con el área de TODOS  (los corchetes son clave)
  U = [b.uc]; V = [b.vc];
  idisp(bw); hold on
  plot(U, V, 'r*')      % centroides encima de la imagen (plot quiere u, v)
  ```
- **Ojo 1:** si no filtrás por clase, **el fondo también es un blob** (el más grande, clase 0, `touch = 1`). Si al contar te sobra uno, es ese.
- **Ojo 2:** `parent` es un **label**, no la posición en el vector `b`. Para buscar los hijos de un blob `k`: `[b.parent] == b(k).label`. (Comparar `parent` con la posición `k` es un error típico: funciona solo si coinciden por casualidad.)
- **Ojo 3:** tarda unos segundos en imágenes grandes (recorre cada región).

### 13.4 Momentos: `mpq`, `upq`, `imoments`
> Teoría: [[Visión#Momentos|Momentos]]

```matlab
m00 = mpq(bw, 0, 0);              % área
uc  = mpq(bw, 1, 0) / m00;        % centroide u
vc  = mpq(bw, 0, 1) / m00;        % centroide v
u20 = upq(bw, 2, 0);              % momentos centrales (respecto del centroide)
u02 = upq(bw, 0, 2);
u11 = upq(bw, 1, 1);
F = imoments(bw);                 % todo junto (área, centroide, elipse...)
```
- `mpq(im, p, q)` = Σ u^p v^q I[u,v]. `upq` es lo mismo pero respecto del centroide.
- Verificación rápida: `mpq(bw,0,0)` tiene que dar igual que `sum(bw(:))`.

**A mano (MATLAB puro), para entender qué hace `iblobs`:**
```matlab
[v, u] = find(region);            % indexación imagen: find da fila, columna
area = numel(u);
uc = mean(u);  vc = mean(v);      % centroide = centro de masa
du = u - uc;   dv = v - vc;
J = [sum(du.^2) sum(du.*dv); sum(du.*dv) sum(dv.^2)];   % matriz de inercia
[vec, val] = eig(J);
[lam, i] = sort(diag(val), 'descend');
a = 2*sqrt(lam(1)/area);  b = 2*sqrt(lam(2)/area);       % semiejes
eje = vec(:, i(1));  theta = atan2(eje(2), eje(1));      % orientación
```
- Los **autovalores** dicen cuánta inercia hay en cada dirección principal; el **autovector** del mayor apunta "a lo largo" del blob.
- Como `v` crece hacia abajo, un `theta` positivo gira **horario** en la pantalla.
- Si `a ≈ b` (figura casi redonda), `theta` no significa nada.

### 13.5 Qué describe cada número y para qué sirve

| Medida | Cambia si roto el objeto? | Cambia si lo agrando? | Sirve para |
|---|---|---|---|
| Cantidad de blobs | No | No | Contar |
| Área | No | **Sí** | Descartar ruido, clasificar por tamaño |
| Centroide | Se mueve con el objeto | — | **Dónde** está (pick and place) |
| Orientación `theta` | **Sí** (es lo que mide) | No | Cómo girar la pinza |
| Aspecto `b/a` | No | No | Redondo vs. alargado |
| Circularidad | No | No | Círculo (1) vs. cuadrado (π/4 ≈ 0.785) vs. forma complicada |
| Jerarquía (padre/hijos) | No | No | Contar agujeros, puntos dentro de una cara |

Las que **no cambian** con la rotación son las que sirven para **reconocer** objetos girados.

### 13.6 Errores comunes con blobs

| Síntoma | Causa | Solución |
|---|---|---|
| Un solo blob enorme | Polaridad al revés: el fondo quedó en 1 | `bw = ~bw` o cambiar `>` por `<` |
| Muchísimos blobs chiquitos | Ruido / umbral malo | Filtrar por área, suavizar antes, `iopen` ⚠️ |
| Dos objetos cuentan como uno | Se tocan | Mejor umbral, `ierode` ⚠️ |
| Una región "encerrada" aparece pegada al fondo (`parent = 0`) | El contorno tiene un **hueco** de 1 pixel | Suavizar con gaussiano y subir un poco el umbral (o `iclose` ⚠️) |
| Sobra un blob | Es el fondo (clase 0) | `'class', 1` |
| Medidas raras | El blob está cortado por el borde | `'touch', 0` |
| `circularity` vacía | Falta `'boundary'` | `iblobs(bw, 'boundary')` |

### 13.7 Aplicación: el número de un dado

**Foto cenital (se ve una cara)** *(código sin probar: no hay una foto cenital en la carpeta)*: el número sale de **contar**, no de medir orientación, y contar no cambia si el dado se mueve o gira.

1. Gris, suavizado leve, umbral con `otsu` (o `niblack` si la luz es despareja).
2. El dado es el blob claro más grande. Los puntos son blobs **hijos** del dado (jerarquía).
3. Filtrar los hijos por área parecida (y circularidad si hace falta) para quedarse solo con puntos reales.
4. La cara es la cantidad de hijos que sobrevivieron. Si da menos de 1 o más de 6, el resultado no es confiable.

```matlab
g  = iconv(imono(iread('dado.jpg', 'double')), kgauss(1));
bw = g > otsu(g);                           % dado claro = 1, puntos oscuros = 0
b  = iblobs(bw, 'boundary');

clase = [b.class]; area = [b.area]; label = [b.label]; padre = [b.parent];
cand = find(clase == 1);                    % regiones claras
[~, k] = max(area(cand));  dado = cand(k);  % la más grande = el dado

hijos = find(padre == label(dado) & clase == 0);     % ¡comparar con el LABEL!
A = area(hijos);
hijos = hijos(abs(A - median(A)) < 0.4*median(A));   % puntos de tamaño parecido
cara = numel(hijos)
```

**Dónde falla:**
- **Polaridad:** con dado oscuro y puntos blancos, todo se invierte. Se puede decidir solo: si los pixeles del borde de la imagen son claros, el fondo es claro.
- **Puntos pegados al borde de la cara** (caras 4 y 6): pueden fusionarse con el contorno.
- **Cámara no cenital:** se ven puntos de otras caras, achatados. Por eso el filtro de área parecida.
- **Sombras y brillos:** blobs falsos o un punto partido en dos → probar Niblack.

**Dado en perspectiva (se ven 3 caras):** contar puntos **por cara** y el orden de las caras. Resuelto y verificado en [[practica_dados]].

**Cómo probar que es robusto:** girar la misma foto (por ejemplo de 0° a 360° cada 15°) con `irotate(..., 'extrapval', 1)` y comprobar que el conteo no cambia. Si cambia, el culpable casi siempre es el umbral o el borde de la imagen.

---

## 14. Ejercicios propuestos
> Para practicar cada tema. Al lado, las funciones del toolbox que hacen falta y lo que hay que saber de ellas.

### Histogramas y funciones punto a punto
> Teoría: [[Visión#Histograma|Histograma]] · [[Visión#Función monádica|Función monádica]] · [[Visión#Función diádica|Función diádica]]
1. **Histograma sano.** Con `ihist` calculá el histograma de una imagen oscura y de una sobreexpuesta. Mostrá que tienen muchos píxeles cerca de 0 o de 255. Corregilas con `inormhist` o `istretch` y comprobá que el histograma se expande. Pregunta: ¿la normalización agrega información o solo reparte la que había?
2. **Threshold y gris a mano.** Convertí una imagen a gris con la fórmula del apunte, 0.3R + 0.59G + 0.11B, y compará contra `imono` (diferencia máxima píxel a píxel). Después umbralizá con `ithresh` y con una función escalón escrita por vos.
3. **Máscara (pantalla verde).** Armá una máscara lógica del fondo verde de una foto y reemplazalo por otra imagen usando operaciones diádicas, sin loops. (Ver [[#Máscaras: elegir muchos pixeles a la vez|máscaras]].)

### Convolución y filtrado
> Teoría: [[Visión#Convolución|Convolución]] · [[Visión#Filtrado por convolución|Filtrado]] · [[Visión#Filtros no lineales|Filtros no lineales]]
4. **Convolución y bordes.** Implementá O[u,v] con la sumatoria del apunte, con 4 loops, y verificá contra `iconv`. Probá las opciones de borde (`'same'`, `'valid'`, `'full'`) y respondé la duda de tu nota: ¿cómo me manejo en un borde? *(Ojo: `iconv` hace correlación; con un kernel no simétrico, tu sumatoria y `iconv` coinciden si usás `I[u+i, v+j]`.)*
5. **Promediador contra gaussiano.** Agregá ruido a una imagen. Filtrá con el kernel 3×3 de 1/9 y con `kgauss(sigma)` usando la regla 3σ = h, w = 2h+1. Medí el error cuadrático contra la original y mostrá el ringing del promediador. Respondé cuánto hay que bajar sigma para igualar su desenfoque.
6. **Ruido sal y pimienta.** Compará `kgauss` con `irank(I,5,1)` ⚠️ (solo MEX) sobre ruido impulsivo. Explicá por qué el filtro no lineal gana acá y el lineal no.

### Bordes y comparación
> Teoría: [[Visión#Detección de bordes|Detección de bordes]] · [[Visión#Kernels doble efecto|Kernels doble efecto]] · [[Visión#Comparación|Comparación]]
7. **Derivadas por convolución.** Calculá el gradiente con el kernel (-0.5, 0, 0.5) y con Sobel (`ksobel`), tanto el kernel como su transpuesto. Armá el módulo `sqrt(Iu²+Iv²)` y la dirección del gradiente (`atan2(Iv, Iu)`).
8. **Propiedad asociativa.** Demostrá numéricamente que D⊗(G⊗I) = (D⊗G)⊗I. Para eso usá `kdgauss(sigma)` o convolucioná vos D con G (con `'full'`) y compará resultados. Medí la diferencia de tiempo entre las dos formas (`tic`/`toc`).
9. **Laplaciano de gaussiana.** Con `klog` y `kdog`, detectá bordes como cruces por cero. Compará con el ejercicio 7. Mostrá el efecto de sigma en la cantidad de bordes y en el ruido.
10. **Template matching.** Recortá un parche de una imagen y buscalo con `isimilarity` en versiones `@sad`, `@ssd` y ZNCC (por defecto). Repetí con la imagen más clara y más oscura, y mostrá cuál de las tres métricas sobrevive al cambio de iluminación. *(Con SAD/SSD el mejor lugar es el **mínimo**.)*

### Morfología, muestreo y warping
> Teoría: [[Visión#Morfología|Morfología]] · [[Visión#Forma y momentos|Forma y momentos]]
11. **Apertura y cierre.** Con `ierode`, `idilate` ⚠️, y en el orden correcto, reproducí el pipeline de tu apunte (a → cierre → b → apertura → c). Probá elementos estructurales `ones(3)` y `kcircle(r)`. Mostrá que la apertura elimina ruido externo y el cierre interno.
12. **Borde morfológico.** Obtené el contorno de un objeto restando la imagen y su erosión (o su dilatación y la imagen). Compará contra `icanny`.
13. **Aliasing.** Reducí una imagen con textura fina saltando píxeles (`im(1:k:end, 1:k:end)`; **`isamp` no existe en el toolbox**) y con filtrado previo gaussiano + submuestreo (`idecimate`). Mostrá el aliasing en el primer caso. Averiguá a qué sigma desaparece.
14. **Warping.** Con `homwarp` o `iscale` e `irotate`, aplicá una transformación afín conocida y su inversa. Medí cuánto se pierde por interpolación (error al volver a la original).

### Momentos y blobs
> Teoría: [[Visión#Momentos|Momentos]] · [[Visión#Blobs|Blobs]] · Funciones: [[#13. Blobs|sección 13]]
15. **Momentos a mano.** Con `mpq(im,p,q)` calculá M00 (área) y el centroide (M10/M00, M01/M00) de una máscara binaria. Verificá contra `iblobs`. Comprobá que el área da lo mismo con `sum(im(:))`.
16. **Segmentación.** Umbralizá la misma imagen con `otsu` (global) y con `niblack` (local) bajo iluminación despareja. Mostrá el caso donde Otsu falla y Niblack no.
17. **Blobs completos.** Con `iblobs(..., 'boundary')`, extraé de cada blob área, centroide, orientación, aspecto r = b/a y circularidad ρ = 4π·m00/perím². Armá una regla que discrimine círculos, rectángulos y formas complejas. Verificá la orientación calculando vos los autovalores de la matriz de inercia.

### Hough
> Teoría: [[Visión#Transformación de Hough|Hough]] · Funciones: [[#5. Detección de rectas con Hough|sección 5]]
18. **Hough paso a paso.** Calculá bordes y aplicá `Hough` sobre una imagen sintética con 2 o 3 líneas. Mostrá el acumulador (θ,ρ) con `mesh(h.A)`, localizá los picos y reconstruí las líneas (`generarlinea`). Comprobá que cada pico corresponde a una línea y estudiá qué pasa con picos duplicados cercanos (`suppress`).

### Visión 3D y estéreo
> Teoría: [[Visión#Visión stereo|Visión stereo]] · [[Visión#Disparidad binocular|Disparidad binocular]]
19. **Disparidad.** Con un par estéreo, elegí puntos clave con `isurf` ⚠️ y emparejalos con el método `match` de los puntos que devuelve (`f1.match(f2)`; **no hay una función suelta `match`**). Calculá la disparidad y usá Z = f·b/d para estimar la profundidad. Graficá Z contra disparidad y marcá dónde cae la resolución.
20. **Geometría epipolar.** Estimá la matriz fundamental con `fmatrix` y dibujá las líneas epipolares con `epiline`. Verificá que cada punto cae sobre su línea, y cuantificá el error con ruido de 1 píxel.

> `isurf` necesita un MEX (OpenSURF) que no viene compilado; si no anda, usar puntos marcados a mano.
