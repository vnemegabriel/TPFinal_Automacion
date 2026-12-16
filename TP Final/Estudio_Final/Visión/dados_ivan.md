# dados_ivan: ¿qué dado es?

> Código: `Practica/dados_ivan.m` · Teoría: [[Visión]] · Funciones: [[vision_funciones]] · Cómo elegir el método: [[la_receta]] · Otra resolución (por caras): [[practica_dados]]

## El problema

- `dados_referencia.png`: 6 dados dibujados en perspectiva, en 2 filas de 3, numerados del 1 al 6.
- `dado_rotado.png`: uno de esos dados, girado y visto desde otro ángulo.

**Objetivo:** que MATLAB diga cuál de los 6 es.

**Resultado:** el rotado tiene **7 puntos** → **dado 1**.

---

## La estrategia en una frase

**Contar los puntos de cada dado** (con blobs) y quedarme con los de la referencia que tengan la misma cantidad. Si hay empate, desempatar con **baricentro** o con **template**.

¿Por qué contar? Porque la cantidad de puntos **no cambia** si el dado gira o se ve desde otro lado. Es la pregunta de [[la_receta]]: *¿qué propiedad no cambia en mis imágenes?*

| Dado | Puntos visibles (caras) | Total |
|---|---|---|
| 1 | 1 + 2 + 4 | **7** |
| 2 | 2 + 4 + 6 | **12** |
| 3 | 3 + 1 + 2 | **6** |
| 4 | 4 + 6 + 2 | **12** |
| 5 | 5 + 1 + 4 | **10** |
| 6 | 6 + 2 + 3 | **11** |

Todos se distinguen por el total **menos el 2 y el 4**: para esos están los métodos de desempate.

---

## Mapa del script

```
1. Cargar            iread + idouble
2. Suavizar/achicar  iconv(kgauss(2)) + 1:2:end         (en color, con el ":" final)
3. Gris              imono   -> guardo g y g_ref
4. Binarizar         umbral "<" + iopen                  (quedan solo los puntos)
5. Separar           for -> dados(i).dados y dados(i).gris
6. Contar referencia iblobs + filtro de área -> ref(j).puntos
7. Contar rotado     iblobs + filtro de área -> puntos
8. Candidatos        find([ref.puntos] == puntos)
9. Desempate         (si hay más de un candidato)
     9a. Baricentro
     9b. Template
10. Funciones        al final del archivo
```

---

## 1. Cargar
```matlab
im = iread('dado_rotado.png');        im = idouble(im);
im_ref = iread('dados_referencia.png'); im_ref = idouble(im_ref);
```
`idouble` pasa de `uint8` (0–255) a `double` (0–1). Sin esto, las cuentas se saturan. Ver [[vision_funciones#1. Cargar y convertir imágenes|cargar y convertir]].

## 2. Suavizar y achicar
```matlab
im = iconv(im, kgauss(2));
im = im(1:2:end, 1:2:end, :);
```
- **Suavizar ANTES de achicar:** si salteo pixeles sin filtrar aparece **aliasing** (detalles finos que se transforman en patrones falsos). Teoría: [[Visión#Filtrado por convolución|filtrado]].
- `1:2:end` = me quedo con 1 de cada 2 filas y columnas → la imagen queda de 450 × 900.
- **El `:` final es obligatorio en color.** Sin él, MATLAB "aplana" las 3 capas una al lado de la otra (por eso antes se veían 3 dados en fila).
- **Lo mismo a las dos imágenes**, si no quedan a distinta escala.

## 3. Pasar a gris y guardarlo
```matlab
im = imono(im);   im_ref = imono(im_ref);
g = im;   g_ref = im_ref;
```
`g` y `g_ref` guardan el **gris** antes de umbralizar, porque `im` e `im_ref` se pisan en el paso siguiente. Los usan el baricentro y el template.

## 4. Binarizar: quedarme solo con los puntos
```matlab
im     = im < 0.3;              im     = iopen(im, kcircle(2));
im_ref = im_ref < 0.57;         im_ref = iopen(im_ref, kcircle(3));
```
- **`<`**: lo oscuro (puntos y contornos) queda en 1.
- **`iopen` (apertura = erosión + dilatación)**: borra todo lo que es **más fino** que el círculo (`kcircle(r)` es un disco de diámetro 2r+1). Las **líneas del contorno** y los **números** de abajo son finos y desaparecen; los **puntos** son "gordos" y sobreviven (vuelven casi a su tamaño con la dilatación). Teoría: [[Visión#Morfología|Morfología]].
- `iopen` necesita el Image Processing Toolbox o el MEX (si te corre, lo tenés).

> ⚠️ **Ojo:** las dos imágenes tienen **umbral y disco distintos** (0.3 con r=2 vs. 0.57 con r=3). Funciona con estas imágenes, pero lo correcto es procesarlas **igual**: si no, los puntos quedan de distinto tamaño en cada una. En el rotado, los 2 puntos de la cara inclinada quedan en ~33 pixeles (cerca del mínimo de 10): están justos.

## 5. Separar la referencia en 6 dados
```matlab
for i = 1:6
    largo_u = size(im_ref,2)/3;          % ancho de cada dado: 900/3 = 300
    if i==1 || i==2 || i==3              % fila de arriba
        filas = 1 : size(im_ref,1)/2;                          % 1:225
        cols  = (i-1)*largo_u+1 : (i-1)*largo_u+largo_u;       % 1:300, 301:600, 601:900
    else                                 % fila de abajo
        filas = size(im_ref,1)/2+1 : size(im_ref,1);           % 226:450
        cols  = (i-4)*largo_u+1 : (i-4)*largo_u+largo_u;       % i-4 -> 0,1,2 (misma columna que 1,2,3)
    end
    dados(i).dados = im_ref(filas, cols);   % binaria
    dados(i).gris  = g_ref (filas, cols);   % mismo recorte en gris
end
```
(En el script está escrito con los rangos adentro de cada línea; es lo mismo.)

- **2 filas de dados → alto / 2; 3 columnas → ancho / 3.**
- **El `+1`:** en MATLAB los índices empiezan en 1. `(i-1)*300` da 0 para el primer dado, y la columna 0 no existe.
- **`dados` es un struct:** cada `dados(i)` es una "ficha" con campos (`.dados`, `.gris`). Se puede agregar cualquier campo nuevo con punto. Para juntar un campo de todas las fichas: `[dados.campo]`.

Errores que aparecieron en el camino (para no repetirlos):

| Error | Por qué |
|---|---|
| `im_ref(i).dados = ...` | `im_ref` es una matriz, no un struct: no tiene campos |
| `length(size(im_ref,1))` | `size(...)` ya es un número; `length` de un número es 1 |
| `if i==1 / i==2` | `/` divide; el "o" es `\|\|` |
| `(size+1):size` → `451:450` | Rango vacío: faltaba el `/2` |
| `ones(3:1)` | `3:1` es un rango vacío; era `ones(3,1)` |

## 6. Contar los puntos de cada dado de referencia
```matlab
for j = 1:6
    ref(j).blobs  = iblobs(dados(j).dados);
    ref(j).puntos = 0;
    for i = 1:numel(ref(j).blobs)
        b = ref(j).blobs(i);
        if b.class == 1 && b.area < 300 && b.area > 10
            ref(j).puntos = ref(j).puntos + 1;
        end
    end
end
[ref.puntos]      % -> 7 12 6 12 10 11
```
- `iblobs` etiqueta **todas** las regiones conectadas, de los dos colores ([[vision_funciones#13. Blobs|blobs]]).
- **`class == 1`**: regiones en 1 = lo oscuro (con el umbral `<`). Las regiones claras (fondo, caras) son `class 0`.
- **Área entre 10 y 300**: descarta basura muy chica y cualquier cosa grande que haya sobrevivido a la apertura.
- **El contador arranca en 0 para cada dado** (`ref(j).puntos = 0`) y la suma va a `ref(j)` (el dado `j`, no el blob `i`).

## 7. Contar los puntos del rotado
Mismo filtro sobre `blobs_im = iblobs(im)` → `puntos = 7`.

## 8. Candidatos
```matlab
candidatos = find([ref.puntos] == puntos);
```
- `[ref.puntos] == puntos` → vector lógico: `[1 0 0 0 0 0]`.
- `find` → **en qué posiciones** hay un 1 = qué dados coinciden → `1`.
- El `if` imprime: ninguno / uno (`%d`) / varios (`mat2str` → `'[2 4]'`).

---

## 9. Desempate: los dos métodos

Solo corre si `numel(candidatos) > 1`, es decir, si el rotado tuviera **12 puntos** (dado 2 o 4).

### ¿Por qué hace falta?
Los dados 2 y 4 son **el mismo dado físico en dos posiciones**: mismas caras (2, 4, 6), en el mismo orden alrededor de la esquina, con los puntos orientados igual. Contar (o contar por cara) no los separa. Pero **no son el mismo dibujo**: por la perspectiva, la cara de arriba es un rombo achatado y las de los costados se ven más grandes. En el dado 2 el 6 está en un costado; en el 4, en otro lugar. Esa diferencia de dibujo es lo que aprovechan los dos métodos.

---

### 9a. Método del BARICENTRO

**Idea:** los 6 puntos de la cara del 6 "tiran" el centro de masa de todos los puntos hacia esa cara. Como el 6 está en lugares distintos en cada dado, el centro de los puntos queda a **distinta distancia** del centro del dado.

```
        silueta del dado
     ┌─────────────────────┐
     │      ·    ·         │
     │   ·    ✚ ─────► ●   │     ✚ = centro del dado (silueta)
     │      ·     · ·      │     ● = centro de los puntos
     │         ·    ·      │     d = distancia ✚→●  (dividida por el tamaño)
     └─────────────────────┘
```

**Pasos** (función `baricentro_dado`):
1. **Centro de los puntos:** de los blobs que son puntos (`class 1`, área en rango), promedio de sus centroides:
   ```matlab
   cp = [mean(U(es_punto)), mean(V(es_punto))];
   ```
2. **Centro del dado:** centroide de la **silueta**. La silueta es todo lo que no es blanco (`gris < 0.95`); me quedo con la mancha **más grande** para dejar afuera el número de abajo (función `silueta`).
3. **Distancia normalizada:**
   ```matlab
   d = norm(cp - cs) / sqrt(S.area);
   ```
   - `norm` = largo del vector entre los dos centros (Pitágoras).
   - Dividir por `sqrt(área)` (que es "el lado" del dado) hace que no dependa del tamaño: un dado el doble de grande da la misma `d`.
4. **Elegir:** el candidato cuya `d` está más cerca de la del rotado (`min` de la diferencia).

**Por qué la distancia y no la dirección:** si giro el dado, la **dirección** de ✚→● gira con él (no sirve para comparar dados girados). La **distancia** no cambia con un giro en el plano → es la medida invariante.

**Valores:** dado 2 → **d = 0.113**, dado 4 → **d = 0.055**.

**Teoría:** el centroide es el momento de orden 1 dividido por el área ([[Visión#Momentos|momentos]]).

**Ventajas:** rápido, solo usa números que ya calculaste con `iblobs`.
**Desventajas:** si el dado está visto desde otro ángulo en 3D, las proporciones de las caras cambian y `d` también.

---

### 9b. Método del TEMPLATE

**Idea:** el dado rotado, recortado, es el **template** (el "sello"). A cada candidato lo giro de a 5° y me fijo en qué ángulo se parece más al template. El candidato que llega al parecido más alto gana.

**Pasos** (función `mejor_zncc`):
1. **Template:** recorto el rotado justo alrededor del dado:
   ```matlab
   T = recortar_dado(g);
   ```
   `recortar_dado` usa la caja (`umin`, `umax`, `vmin`, `vmax`) de la silueta.
2. **Margen blanco** alrededor del candidato, para que al girarlo no se corten las puntas (`irotate` devuelve una imagen **del mismo tamaño**: lo que se sale, se pierde):
   ```matlab
   m = ceil(0.3 * max(size(R)));
   P = ones(size(R) + 2*m);          % ones = blanco
   P(m+1:end-m, m+1:end-m) = R;      % el dado en el medio
   ```
   0.3 alcanza para cualquier ángulo (la diagonal es 1.41 veces el lado).
3. **Para cada ángulo** (0:5:355):
   ```matlab
   Rr = irotate(P, deg2rad(a), 'extrapval', 1);   % girar; esquinas nuevas en blanco
   Rr = recortar_dado(Rr);                        % recortar de nuevo (el dado girado ocupa otro rectángulo)
   Rr = achicar_a(Rr, size(T,1), size(T,2));      % mismo tamaño que el template
   s  = zncc(Rr, T);                              % parecido
   ```
   - `irotate` usa **radianes** y gira **antihorario** con ángulo positivo.
   - `'extrapval', 1`: las esquinas que aparecen al girar se pintan de blanco (como el fondo). Sin esto serían negras y "parecerían dado".
   - `achicar_a` elige filas y columnas con `linspace` (vecino más cercano). Hace falta porque **`zncc` compara dos parches del mismo tamaño**.
   - `zncc` da un número entre -1 y 1 (1 = idénticos). Es "Z" (le resta la media) y "N" (normaliza): **no le importan los cambios de brillo ni de contraste**.
4. **Elegir:** me quedo con el mejor `s` de cada candidato y gana el más alto (`max`).

**Por qué no usé `isimilarity`:** `isimilarity` **desliza** el template por toda una imagen grande para encontrar *dónde* está. Acá ya sé dónde está cada dado (lo recorté); solo quiero saber *cuánto se parecen*, así que comparo los dos recortes directo con `zncc`. Es lo mismo que hace `isimilarity` en cada posición, pero una sola vez.

**Teoría:** [[Visión#Comparación|template matching]] · funciones: [[vision_funciones#7. Template matching|template]].

**Ventajas:** usa toda la información del dibujo (no solo dónde están los puntos); además devuelve el **ángulo** en que está girado.
**Desventajas:** más lento (72 giros por candidato); falla con cambio de perspectiva o de escala muy distinta.

---

### Verificación de los dos métodos

El rotado de la consigna tiene 7 puntos, así que no hay empate. Para probar el desempate, armé consultas "de mentira": el dado 2 y el dado 4 de la referencia **girados 70° y 200°** (probado en Octave con el toolbox).

| Consulta | d del rotado | Baricentro elige | ZNCC dado 2 | ZNCC dado 4 | Template elige | Ángulo hallado |
|---|---|---|---|---|---|---|
| Dado 4 girado 70° | 0.056 | **4** ✔ | 0.84 | **0.98** | **4** ✔ | 70° |
| Dado 4 girado 200° | 0.056 | **4** ✔ | 0.85 | **0.98** | **4** ✔ | 200° |
| Dado 2 girado 70° | 0.112 | **2** ✔ | **0.98** | 0.84 | **2** ✔ | 70° |
| Dado 2 girado 200° | 0.112 | **2** ✔ | **0.98** | 0.85 | **2** ✔ | 200° |

Los dos métodos coinciden en todos los casos. Cuando **dos métodos independientes** dan lo mismo, la respuesta es confiable.

---

## Comparación de los tres métodos

| | Contar puntos | Baricentro | Template |
|---|---|---|---|
| Qué mide | Cantidad de blobs-punto | Distancia centro de puntos ↔ centro del dado | Parecido pixel a pixel |
| ¿Soporta giro en el plano? | Sí | Sí (uso la distancia) | Sí (pruebo ángulos) |
| ¿Soporta otra perspectiva 3D? | **Sí** | No | No |
| ¿Separa el 2 del 4? | No | **Sí** | **Sí** |
| Velocidad | Rápido | Rápido | Lento |
| Uso | **Siempre primero** | Desempate | Desempate / confirmar |

**Orden lógico:** primero **contar** (lo más robusto). Solo si hay empate, **baricentro** y/o **template**.

---

## Funciones al final del script

En un script de MATLAB, las funciones propias van **al final del archivo**. Cada una recibe datos y devuelve un resultado, sin tocar las variables del script.

| Función | Entra | Sale | Para qué |
|---|---|---|---|
| `silueta(gris)` | imagen gris de un dado | struct con `uc`, `vc`, `area`, `caja` | Centro, tamaño y rectángulo del dado |
| `recortar_dado(gris)` | imagen gris | recorte justo del dado | Template / volver a recortar después de girar |
| `achicar_a(A, h, w)` | imagen, alto, ancho | imagen de `h × w` | Igualar tamaños para `zncc` |
| `baricentro_dado(gris, blobs, amin, amax)` | gris, blobs, rango de área | `d` | Método 1 |
| `mejor_zncc(T, gris_ref, angulos)` | template, gris del candidato, ángulos | mejor ZNCC y su ángulo | Método 2 |

---

## Para el parcial: qué me llevo

1. **Antes de programar:** ¿qué propiedad no cambia? Acá, la **cantidad** de puntos → blobs.
2. **Procesar igual las dos imágenes** (mismo filtro, misma escala, mismo umbral).
3. **Mirar cada paso** con `idisp` antes de seguir.
4. **Si hay empate,** buscar otra propiedad (posición de los puntos → baricentro; aspecto completo → template).
5. **Template matching** compara pixeles: necesita misma escala y misma perspectiva. El giro se puede resolver probando ángulos.
6. **Verificar** con casos donde sé la respuesta (por ejemplo, girar una imagen de referencia).
