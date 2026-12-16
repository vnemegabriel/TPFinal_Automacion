# Funciones usadas en los códigos de Visión (`vision1.m`, `vision2.m`, `vision3.m`)

Los scripts usan tres tipos de funciones:

- **Machine Vision Toolbox de Peter Corke (MVTB)**: casi todas las que empiezan con `i` (`iread`, `idisp`, `iconv`...), más `kgauss`, `ksobel`, `klaplace`, `Hough`, `homography`, `Movie`, etc.
- **MATLAB nativo**: `imread`, `figure`, `mesh`, `find`, `input`, `size`...
- **Funciones propias de Rodolfo** (están en `Codigos_rodolfo`): `histograma`, `vermovimiento` y `generarlinea`. Para que MATLAB las encuentre, el `.m` tiene que estar en la misma carpeta que el script (o en el path).

Teoría de cada tema: [[Visión]].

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
- **Qué hace:** convoluciona, `O[u,v] = Σ I[u+i,v+j]·K[i,j]`.
- **Input:** imagen (`double`) y kernel. **Primero la imagen, después el kernel.**
- **Output:** imagen del mismo tamaño que la original.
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
> Teoría: [[Visión#Forma y momentos|Forma y momentos]] · [[Visión#Visión stereo|Visión stereo]]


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

---

## 7. Template matching
> Teoría: [[Visión#Comparación|Comparación]]


### `isimilarity`
- **Qué hace:** desliza el template por toda la imagen y en cada posición mide qué tan parecidos son.
- **Input:** el template (recorte chico) y la imagen. **Primero el template.**
- **Output:** mapa del tamaño de la imagen; cada valor indica el parecido (máximo cerca de 1 donde coinciden).
- **Cómo se usa:**
  ```matlab
  template0 = warpedth(265:307, 543:569);      % recorte de un "0"
  cerodetect = isimilarity(template0, warpedth);
  mesh(cerodetect)
  ```

### `peak2`
- **Qué hace:** busca los picos más altos de una matriz 2D.
- **Input:** la matriz, el radio de vecindad para considerar que algo es un pico (`1`) y cuántos picos querés (`'npeaks', 5`).
- **Output:** `[valores, posiciones]`. `posiciones` es `2 × N` con `[u; v]` (columna; fila) de cada pico.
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
Una máscara es una imagen lógica del mismo alto y ancho. Sirve como índice: "estas posiciones sí, estas no".
```matlab
mask = im > 0.5;          % dónde
im(mask) = 0;             % pongo en negro todos esos pixeles de una
valores = im(mask);       % o los saco todos a un vector
```

**Ejemplo completo: pantalla verde (Mask diádica)**
```matlab
fg = idouble(iread('persona_verde.png'));   % foto con fondo verde
bg = idouble(iread('fondo.png'));           % fondo nuevo, MISMO tamaño

R = fg(:,:,1);  G = fg(:,:,2);  B = fg(:,:,3);
mask = (G > R + 0.15) & (G > B + 0.15);     % true donde el pixel es "verde"

% Opción 1: con indexado lógico, canal por canal
out = fg;
for c = 1:3
    canal = out(:,:,c);
    fondo = bg(:,:,c);
    canal(mask) = fondo(mask);   % copio del fondo SOLO donde hay verde
    out(:,:,c) = canal;
end

% Opción 2: con la multiplicación de la teoría
out = fg .* ~mask + bg .* mask;  % ~mask conserva la persona, mask mete el fondo

% Opción 3: función de Corke
out = ipixswitch(mask, bg, fg);  % donde mask es true toma bg, si no fg

idisp(out)
```
Se usa "G mayor que R y que B" y no solo `G > 0.5` porque algo blanco también tiene mucho verde y se lo comería la máscara.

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

## 12. Recetas: qué proceso hacer para cada análisis

Cada receta es una cadena de pasos. La regla general: **preparar → limpiar → resaltar lo que me interesa → binarizar → extraer números**.

> Las funciones marcadas con ⓒ aparecen en las clases pero no en los scripts de Rodolfo; revisá la sintaxis con `help nombre` antes de usarlas.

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
obj = iclose(obj, S);      % ⓒ tapa agujeritos dentro del objeto
obj = iopen(obj, S);       % ⓒ borra puntitos sueltos de afuera
```
- Regla: **apertura borra lo que sobra afuera, cierre rellena lo que falta adentro**. El orden depende de qué ruido tenés más.
- Para sacar solo el contorno de una figura: `contorno = obj & ~ierode(obj, S);` ⓒ (figura menos su versión erosionada).

### 12.5 Ruido "sal y pimienta" (pixeles sueltos blancos y negros)
```matlab
im = irank(im, 5, 1);      % ⓒ mediana en ventana 3x3
```
- **No uses el gaussiano para esto:** promedia el ruido con los vecinos y lo desparrama. La mediana lo descarta.

### 12.6 Contar y medir objetos (blobs)
```matlab
obj = im > otsu(im);       % 1) binarizar   (12.3)
obj = iopen(obj, ones(3)); % 2) limpiar     (12.4)
b = iblobs(obj);           % ⓒ 3) segmentar y describir
b.area, b.uc, b.vc         % área y centroide (u, v) de cada blob
```
- Filtrá blobs por **área** para descartar basura (los muy chicos son ruido).
- Orientación (elipse equivalente), relación de aspecto y circularidad sirven para distinguir formas: círculo ≈ 1, cuadrado ≈ π/4.
- El centroide es indexación **matemática** (u, v).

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
