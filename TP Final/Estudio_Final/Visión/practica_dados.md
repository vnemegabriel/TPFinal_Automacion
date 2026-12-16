# Práctica: ¿qué dado es?

> Código: `Practica/dados.m` · Funciones: [[vision_funciones]] · Teoría: [[Visión]] · Cómo elegir el método: [[la_receta]]

## El problema

Tengo dos imágenes:
- `dados_referencia.jpg`: seis dados dibujados en perspectiva, numerados del 1 al 6. De cada uno se ven **3 caras**.
- `dado_rotado.jpg`: uno de esos dados, **girado y visto desde otro ángulo**.

Quiero que MATLAB diga cuál de los seis es.

**Resultado (verificado):** el dado rotado muestra las caras con 1, 2 y 4 puntos en ese orden horario → **es el dado 1**.

---

## 1. Por qué no anduvieron los primeros intentos

### Intento A: rotar + template matching (`isimilarity`)

La idea era recortar el dado, girarlo de a 5° y buscarlo en la referencia. Falla por la limitación que está en la teoría ([[Visión#Comparación|Comparación]]): **el template matching no soporta cambios de perspectiva**. El dado rotado no es el dibujo de referencia girado en el plano: está visto desde otro ángulo en 3D (en la referencia la cara de arriba es un rombo achatado; en la rotada, la cara del 1 se ve casi cuadrada). Girar en 2D nunca convierte una vista en la otra. Simulado, el método elegía el dado 3.

Errores de código que aparecieron en el camino (sirven para el parcial):

| Error | Causa | Arreglo |
|---|---|---|
| `template must have odd dimensions` | `isimilarity` centra el template en cada pixel: necesita un pixel central | Sacar una fila/columna si `mod(size(T,1),2)==0` |
| `CLim ... second element greater than first` en `idisp` | `detect` era todo `NaN`: el template era la imagen entera (el `find` agarraba el fondo) | Recortar **solo el dado**; `detect(isnan(detect)) = 0` |
| `Unable to perform assignment ... different number of elements` | `peak2` devolvió vacío (no encontró pico) | Usar `[val, idx] = max(detect(:))` + `ind2sub` |
| Se cortaban las puntas al rotar | `irotate` devuelve una imagen **del mismo tamaño** que la de entrada | Agregar un margen de ceros antes de rotar |

### Intento B: bordes con gradiente

```matlab
im_th = imbordenorm < 0.45;
```
Lo que se veía (dado con líneas punteadas y casi sin puntos) tiene tres causas:
1. **El umbral está al revés.** `imbordenorm` es **grande en los bordes**. Con `<` te quedás con lo que *no* es borde: el fondo queda blanco (1) y los bordes negros (0). Por eso `find(im_th)` después agarraba toda la imagen.
2. **Los puntos desaparecen.** Un punto es una mancha negra *pareja*: adentro la derivada es 0. El gradiente solo marca su contorno, que en un punto chico es casi nada.
3. **Líneas punteadas.** El dibujo ya tiene contornos negros de 2–3 pixeles. El kernel `[-1/2 0 1/2]` compara el vecino de la izquierda con el de la derecha *salteando el del medio*: en el centro de una línea fina da ≈ 0, y cada línea se vuelve dos bordes finitos. Además, `idisp` muestra 1800 pixeles en una ventana de ~800, así que muchas líneas de 1 pixel ni se dibujan.

**Conclusión:** en un dibujo que *ya tiene* contornos, el gradiente no suma. El gradiente sirve en fotos reales, donde los objetos no tienen línea dibujada (ver [[la_receta]]).

---

## 2. La idea que sí funciona: describir, no comparar

En vez de comparar pixeles, **describo cada dado con números que no cambian si lo giro o lo miro desde otro lado**:

1. **Cuántos puntos tiene cada cara visible.**
2. **En qué orden aparecen las caras** al recorrer el dado en sentido horario.

Girar el dado en el plano solo cambia *por qué cara empiezo* a recorrer: la secuencia `[1 2 4]` puede aparecer como `[2 4 1]` o `[4 1 2]`, pero nunca como `[1 4 2]` (eso sería un espejo).

Para contar puntos por cara uso **blobs y su jerarquía** ([[Visión#Blobs|Blobs]], [[vision_funciones#13. Blobs|funciones de blobs]]).

### La jerarquía de un dado dibujado

Si binarizo "oscuro = 1", la imagen queda como cajas una dentro de otra:

```
fondo blanco (clase 0, toca el borde)
└── contorno negro del dado (clase 1)
    ├── cara A (clase 0)
    │   └── punto, punto, ...   (clase 1)
    ├── cara B (clase 0)
    │   └── punto, ...
    └── cara C (clase 0)
        └── punto, ...
```

`iblobs` le da a cada blob un campo `parent` = el **label** del blob que lo encierra. Entonces:
- las **caras** son blobs claros cuyo padre es el contorno,
- los **puntos de una cara** son blobs oscuros cuyo padre es esa cara.

---

## 3. El código, paso a paso

### Paso 1: cargar y pasar a gris
```matlab
im     = iread('dado_rotado.jpg', 'double');
im_ref = iread('dados_referencia.jpg', 'double');
g      = imono(im);
g_ref  = imono(im_ref);
```
- `iread(..., 'double')` lee y convierte a 0–1 en un paso (equivale a `idouble(iread(...))`).
- `imono` deja una sola capa. El punto **rojo** en gris queda ≈ 0.25 (oscuro), así que se cuenta igual que los negros sin hacer nada especial.

Teoría: [[Visión#Escala de grises|Escala de grises]].

### Paso 2: suavizar y umbralizar
```matlab
gs     = iconv(g,     kgauss(1));
gs_ref = iconv(g_ref, kgauss(1));
th = 0.55;
bw     = gs     < th;     % oscuro = 1
bw_ref = gs_ref < th;
```
- **Por qué `<`:** quiero que los contornos y los puntos valgan 1.
- **Por qué suavizar antes:** sin el gaussiano, con `g < 0.45` el borde de la cara del 2 tenía un **hueco** de un pixel. El fondo "se metía" por ahí y esa cara dejaba de estar encerrada: aparecía como parte del fondo (`parent = 0`, `touch = 1`) y el dado quedaba con 2 caras. El gaussiano desparrama un poco la tinta de las líneas: con un umbral un poco más alto (0.55), las líneas quedan más gruesas y cerradas.
- **Por qué 0.55:** lo probé. Anda entre **0.5 y 0.6**. Con 0.7 deja de andar: las caras laterales grises (≈ 0.65) pasan a contar como "oscuro" y se pegan al contorno.
- Se podría cerrar huecos con morfología (`idilate`, `iclose`), pero esas funciones **necesitan el Image Processing Toolbox o el MEX compilado**. El gaussiano hace el mismo trabajo con `iconv`, que siempre anda.

Teoría: [[Visión#Filtrado por convolución|Filtrado por convolución]], [[Visión#Thresholding (C=2)|Thresholding]].

### Paso 3: blobs
```matlab
b     = iblobs(bw);
b_ref = iblobs(bw_ref);
```
- Hace la **segmentación** (qué pixeles están conectados) y la **descripción** (área, centroide, padre...) de cada blob, de las dos clases (0 y 1).
- Tarda unos segundos por imagen.
- Para sacar un dato de **todos** los blobs a la vez: `[b.area]`, `[b.class]`, `[b.parent]`, etc. (vector con uno por blob).

En el dado rotado salen 12 blobs: el fondo, el contorno, 3 caras y 7 puntos.

### Paso 4: agrupar en dados (función `describir_dados`)
```matlab
D     = describir_dados([b.class], [b.area], [b.label], [b.parent], [b.touch], [b.uc], [b.vc]);
D_ref = describir_dados([b_ref.class], [b_ref.area], ...);
```
La función recibe vectores (un valor por blob) y hace esto:

**4a. Clasificar los blobs**
```matlab
es_cara  = (clase == 0) & ~toca & (area > 2000);
es_punto = (clase == 1) & (area > 50) & (area < 3000);
```
- **Cara:** región clara (clase 0) que **no toca el borde** de la imagen (el fondo sí lo toca) y es grande.
- **Punto:** región oscura (clase 1) de tamaño chico. El mínimo 50 saca basura; el máximo 3000 saca los contornos. Los puntos medidos van de ~250 (caras muy inclinadas) a ~620 pixeles.
- Son **máscaras lógicas**: vectores de true/false, uno por blob.

**4b. Agrupar las caras por dado**
```matlab
contornos = unique(padre(caras));
for c = contornos
    ic = caras(padre(caras) == c);
    if numel(ic) ~= 3, continue; end
```
Las 3 caras de un mismo dado tienen **el mismo padre**: el contorno negro de ese dado. `unique` da la lista de contornos distintos; para cada uno, `ic` son sus caras.

**4c. Contar puntos de cada cara**
```matlab
n(j) = sum(es_punto & (padre == label(ic(j))));
```
"Cuántos blobs son puntos **y** tienen como padre a la cara j". `sum` de un vector lógico cuenta los `true`.

**4d. Ordenar las caras en sentido horario**
```matlab
cu = mean(uc(ic));  cv = mean(vc(ic));
ang = atan2(vc(ic) - cv, uc(ic) - cu);
[~, orden] = sort(ang);
secuencia = n(orden);
```
- `(cu, cv)` es el centro del dado (promedio de los centroides de las caras).
- `atan2` da el ángulo de cada cara alrededor del centro.
- **Ojo con la indexación:** `v` crece hacia abajo ([[vision_funciones#Indexación imagen vs. indexación matemática|indexación]]), así que un ángulo creciente gira en sentido **horario** en la pantalla. Como uso la misma convención en las dos imágenes, no importa: lo que importa es que sea la misma.

### Paso 5: numerar los dados de referencia
```matlab
col  = ceil(D_ref(k).centro(1) / (ancho/3));   % 1, 2 o 3
fila = ceil(D_ref(k).centro(2) / (alto/2));    % 1 o 2
numero(k) = (fila-1)*3 + col;
```
`iblobs` no devuelve los dados en orden 1..6, así que los numero por su posición: el centro dice en qué tercio horizontal y en qué mitad vertical cae.

### Paso 6: comparar
```matlab
for corrimiento = 0:2
    if isequal(circshift(D_ref(k).secuencia, [0 corrimiento]), s)
```
- `circshift` "rota" el vector: `[1 2 4]` → `[4 1 2]` → `[2 4 1]`. Es la forma de decir "empezá por cualquier cara".
- `isequal` compara los vectores completos.

### Paso 7: mostrar
Escribe sobre cada cara cuántos puntos contó (con `text` en la posición `(uc, vc)`, indexación matemática) y pone en el título el resultado.

---

## 4. Resultados (verificados)

| Dado | Secuencia horaria |
|---|---|
| 1 | `[1 2 4]` |
| 2 | `[2 6 4]` |
| 3 | `[3 2 1]` |
| 4 | `[4 2 6]` |
| 5 | `[5 1 4]` |
| 6 | `[6 2 3]` |
| **Rotado** | **`[1 2 4]` → dado 1** |

---

## 5. Limitaciones (para pensar)

- **Los dados 2 y 4 son indistinguibles con este método.** `[4 2 6]` corrido es `[2 6 4]`: mismas caras, mismo orden. Para separarlos habría que mirar la *disposición* de los puntos (hacia dónde apunta la diagonal del 2, por ejemplo). Por eso el script avisa "Ambiguo" si coinciden varios.
- **Necesita ver 3 caras.** Si la foto es cenital (se ve 1 sola cara), alcanza con contar los puntos de esa cara.
- **El umbral depende de las imágenes.** Con fotos reales (sombras, brillos) conviene `otsu` o, con iluminación despareja, `niblack` ([[Visión#Método de Otsu|Otsu]], [[Visión#Método de Niblack|Niblack]]).
- **Validación:** si una cara da más de 6 puntos, o el dado no tiene 3 caras, el resultado no es confiable.

## 6. Cómo probar que es robusto

Rotar la imagen y ver que la respuesta no cambia:
```matlab
im2 = irotate(im, deg2rad(37), 'extrapval', 1);   % 'extrapval',1 -> esquinas blancas, no negras
```
`irotate` gira en sentido **antihorario** para ángulos positivos y devuelve una imagen **del mismo tamaño** (lo que se sale se pierde): si el dado está cerca del borde, conviene agrandar antes.

## 7. Qué me llevo

- **Template matching** compara pixeles: sirve si el objeto aparece igual (mismo tamaño, sin rotar, misma perspectiva).
- **Blobs** describen formas con números (cuántos, área, jerarquía): sirven cuando el objeto puede estar rotado o deformado pero su *estructura* se mantiene.
- Antes de programar, preguntar: **¿qué propiedad del objeto no cambia en mis fotos?** Eso es lo que hay que medir. Ver [[la_receta]].

---

## 8. Desempate: ¿dado 2 o dado 4?
> Código: `Practica/dados_ivan.m`, sección "DESEMPATE" (corre sola si hay más de un candidato).

Si el dado tiene **12 puntos**, contar no alcanza: los dados 2 y 4 tienen las mismas caras (2, 4 y 6) en el mismo orden. Son el mismo dado físico en dos posiciones. Pero **no son el mismo dibujo**: por la perspectiva, la cara de arriba se ve más achatada que las de los costados, así que los puntos quedan repartidos distinto. Dos formas de aprovechar eso:

### Método 1: baricentro
**Idea:** comparar dónde está el "centro de masa" de los puntos respecto del centro del dado.

1. **Centro de los puntos:** promedio de los centroides `(uc, vc)` de los blobs que son puntos.
2. **Centro del dado:** centroide de la **silueta** (todo lo que no es blanco: `gris < 0.95`, me quedo con la mancha más grande para dejar afuera el número de abajo).
3. **Distancia** entre los dos, **dividida por `sqrt(área de la silueta)`**: así no depende del tamaño del dado.
4. Me quedo con el candidato cuya distancia se parece más a la del rotado.

**Por qué la distancia y no la dirección:** si el dado gira, la **dirección** del desplazamiento gira con él (no sirve para comparar), pero la **distancia** no cambia.

**Valores medidos:** dado 2 → **0.113**, dado 4 → **0.055**. Son bien distintos.

### Método 2: template matching
**Idea:** el dado rotado recortado es el *template*. A cada candidato lo giro de a 5°, lo recorto, lo llevo al mismo tamaño que el template y comparo pixel a pixel con ZNCC. Gana el que más se parece en algún ángulo.

Detalles que hacen que funcione:
- **Margen blanco antes de girar** y `irotate(..., 'extrapval', 1)`: así no se cortan las puntas y las esquinas nuevas quedan blancas como el fondo.
- **Volver a recortar** después de girar: el dado girado ocupa otro rectángulo.
- **Mismo tamaño** que el template (`achicar_a`, eligiendo filas y columnas con `linspace`): `zncc` compara dos parches **del mismo tamaño**.
- `zncc(A, B)` da un número entre -1 y 1 (1 = idénticos) y no le importan los cambios de brillo.

### Verificación
Probé los dos métodos (en Octave, con el toolbox) armando consultas "falsas": el dado 2 y el dado 4 de la referencia **girados 70° y 200°**.

| Consulta | Baricentro (d) | Elige | ZNCC dado 2 | ZNCC dado 4 | Elige |
|---|---|---|---|---|---|
| Dado 4 girado 70° | 0.056 | **4** ✔ | 0.84 | **0.98** | **4** ✔ |
| Dado 4 girado 200° | 0.056 | **4** ✔ | 0.85 | **0.98** | **4** ✔ |
| Dado 2 girado 70° | 0.112 | **2** ✔ | **0.98** | 0.84 | **2** ✔ |
| Dado 2 girado 200° | 0.112 | **2** ✔ | **0.98** | 0.85 | **2** ✔ |

El template además encuentra el ángulo exacto (70° y 200°).

### Límite (importante)
Los dos métodos funcionan si la consulta es **el mismo dibujo girado en el plano**. Si el dado está visto desde **otro ángulo en 3D** (como `dado_rotado`, donde la cara del 1 se ve casi cuadrada), las proporciones de las caras cambian: la distancia del baricentro cambia y el template deja de coincidir. Contar puntos, en cambio, sigue funcionando. Por eso el orden lógico es: **primero contar** (robusto) y **solo si hay empate** usar baricentro o template.
