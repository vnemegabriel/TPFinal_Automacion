# Pez: velocidad de los peces entre dos fotos

> Código: `Pez/pez.m` · Funciones: [[vision_funciones]] · Teoría: [[Visión]] · Cómo elegir el método: [[la_receta]]

## El enunciado, en corto

Una cámara en el fondo del mar saca **una foto por segundo**. La foto cubre **3 m × 1.7 m**.

**Entrada:** dos frames seguidos.
**Salida:** el frame 2 con cada pez **numerado** (los que aparecen en los dos frames) y un texto con la **velocidad** de cada uno.

Imágenes de la carpeta:
- `image.png` → frame 1 (t = 0 s)
- `image (1).png` → frame 2 (t = 1 s)
- `image (3).png` → **el fondo solo, sin peces**
- `image (2).png` → cómo tiene que quedar la salida

---

## La idea (conceptual)

**1. Lo que se mueve es lo que no está en el fondo.** Tengo una foto del fondo vacío (arena, caracol, algas). Si a cada frame le **resto el fondo**, todo lo que no cambió da ≈ 0, y lo único que queda distinto de cero son **los peces**. Es una **operación diádica** (dos imágenes → una), como la máscara de pantalla verde. Teoría: [[Visión#Función diádica|función diádica]].

**2. Cada pez es un blob.** Umbralizo la diferencia y cada mancha es un pez. De cada uno saco con `iblobs` su **centroide** (dónde está), su **área** (qué tan grande es) y su **caja** (para dibujar el rectángulo). Teoría: [[Visión#Blobs|blobs]].

**3. ¿Cuál es cuál? → por cómo se ven, no por dónde están.** En un segundo un pez puede cruzar media imagen (el pez rayado pasa de la derecha a la izquierda). Si emparejara "el más cercano", me equivocaría. En cambio, **el color y el tamaño de un pez no cambian** entre una foto y la otra. Entonces emparejo cada pez del frame 2 con el del frame 1 **de color promedio y área más parecidos**. (Es la pregunta de [[la_receta]]: ¿qué no cambia? El aspecto del pez, no su posición.)

**4. Velocidad = distancia / tiempo.** Cuánto se movió el centroide, en pixeles, pasado a **metros** con la escala de la foto (3 m / 960 px en horizontal, 1.7 m / 540 px en vertical), dividido 1 s.

```
frame1 - fondo ──► máscara ──► blobs (centro, área, color) ─┐
                                                             ├─► emparejar por color y área ──► Δposición ──► m/s
frame2 - fondo ──► máscara ──► blobs (centro, área, color) ─┘                                         │
                                                                         frame 2 con rectángulos y números ◄┘
```

---

## Paso a paso

### Paso 0: datos y escala
```matlab
frame1 = idouble(iread('image.png'));
frame2 = idouble(iread('image (1).png'));
fondo  = idouble(iread('image (3).png'));
dt = 1;  ancho_m = 3;  alto_m = 1.7;
[alto_px, ancho_px, ~] = size(frame1);         % 540 x 960
m_por_px_u = ancho_m / ancho_px;               % 3/960   = 0.0031 m por pixel
m_por_px_v = alto_m  / alto_px;                % 1.7/540 = 0.0031 m por pixel
```
- `idouble` antes de restar: en `uint8` la resta satura y los negativos se pierden ([[vision_funciones#10. Cómo manipular fotos en MATLAB|tipos de dato]]).
- `[alto, ancho, ~] = size(...)`: el `~` descarta el 3 (las capas de color).

### Paso 1: detectar los peces (función `detectar_peces`)
**a) Restar el fondo**
```matlab
dif = sum(abs(frame - fondo), 3);
```
- `frame - fondo` resta pixel a pixel en las 3 capas.
- `abs`: me importa **cuánto** cambió, no si se aclaró u oscureció.
- `sum(..., 3)` suma las 3 capas → una sola imagen en gris: 0 = igual al fondo; grande = algo nuevo.

**b) Suavizar y umbralizar**
```matlab
dif = iconv(dif, kgauss(2));
mascara = dif > 0.1;
```
- El gaussiano une los pedacitos de un mismo pez: algunas partes del pez (las rayas celestes) se parecen al agua y, sin suavizar, el pez podría quedar partido en varios blobs.
- `> 0.1`: 1 = algo que no estaba en el fondo.
- Las algas, el caracol y la arena desaparecen solos: están igual en el frame y en el fondo.

**c) Blobs y filtro**
```matlab
b = iblobs(mascara);
L = ilabel(mascara);
if b(k).class ~= 1 || b(k).area < 500, continue; end
```
- `class == 1`: las manchas en 1 (los peces). La clase 0 es el agua.
- `area < 500` descarta ruido (cualquier pixel suelto).
- `continue` salta a la siguiente vuelta del `for` sin hacer nada más con ese blob.

**d) Color promedio de cada pez**
```matlab
region = (L == b(k).label);      % máscara de ESTE pez
color(c) = mean(capa(region));   % promedio de la capa c solo dentro del pez
```
- `ilabel` da una imagen donde cada pixel vale el número de su blob. `L == label` es la máscara de un solo pez ([[vision_funciones#13. Blobs|blobs]]).
- `capa(region)` saca solo los pixeles del pez (indexación lógica); `mean` los promedia. Resultado: el color "típico" del pez, `[R G B]`.

**e) Guardar todo en un struct**
```matlab
p.uc = b(k).uc;  p.vc = b(k).vc;  p.area = b(k).area;
p.caja  = [b(k).umin b(k).umax b(k).vmin b(k).vmax];
p.color = color;
P(end+1) = p;
```
Una "ficha" por pez: dónde está, qué tamaño tiene, su rectángulo y su color.

### Paso 2: numerar de izquierda a derecha
```matlab
[~, orden] = sort([P2.uc]);
P2 = P2(orden);
```
`sort` devuelve en qué orden quedan los centroides de menor a mayor `u`; reordeno las fichas con ese orden. Así el pez 1 es el de más a la izquierda (como en el ejemplo).

### Paso 3: emparejar (cada pez del frame 2 con uno del frame 1)
```matlab
dif_color = norm(P1(i).color - P2(j).color);
dif_area  = abs(P1(i).area - P2(j).area) / max(P1(i).area, P2(j).area);
dif(i) = dif_color + dif_area;
dif(usado) = Inf;
[d_min, i] = min(dif);
if d_min > 0.2, continue; end
```
- **Diferencia de color**: distancia entre los dos colores `[R G B]` (0 = mismo color).
- **Diferencia de área**: relativa (0 = mismo tamaño; 0.1 = 10% distinto).
- Me quedo con el pez del frame 1 que menos difiere.
- `usado`: marca los peces del frame 1 ya asignados, para no asignar dos veces el mismo.
- Si ni el mejor se parece (`> 0.2`), es un pez que **entró o salió** de la foto: no aparece en los dos frames y no se numera (lo pide el enunciado).

### Paso 4: velocidad
```matlab
du = P2(j).uc - P1(i).uc;                 % pixeles en horizontal
dv = P2(j).vc - P1(i).vc;                 % pixeles en vertical
dist_m = sqrt( (du*m_por_px_u)^2 + (dv*m_por_px_v)^2 );   % Pitágoras, en metros
vel = dist_m / dt;
```
- Cada componente se pasa a metros con **su** escala (horizontal y vertical pueden ser distintas).
- Teoría: el centroide es el momento de orden 1 dividido el área ([[Visión#Momentos|momentos]]).

### Paso 5: dibujar en el frame 2
```matlab
c = P2(j).caja;     % [umin umax vmin vmax]
plot([c(1) c(2) c(2) c(1) c(1)], [c(3) c(3) c(4) c(4) c(3)], 'r-')
text(c(2), c(4), sprintf(' %d', tag), ...)
```
- El rectángulo se dibuja uniendo las 4 esquinas y volviendo a la primera (5 puntos).
- `plot` y `text` usan **(u, v)** (indexación matemática).

---

## Resultado (probado en Octave con el toolbox de Corke)

```
Peces en frame 1: 2   |   en frame 2: 2
Pez 1 - 1.94 m/s
Pez 2 - 1.10 m/s
```
Coincide con el ejemplo del enunciado (1,93 m/s y 1,1 m/s; la diferencia de 0.01 es por redondeo del centroide).

- **Pez 1** (rayado): se movió 622 px a la izquierda → 622 × 3/960 = 1.94 m en 1 s.
- **Pez 2** (payaso): 310 px a la derecha y 161 px hacia arriba → √(0.97² + 0.51²) = 1.10 m en 1 s.

**¿Por qué no emparejar por cercanía?** Distancias entre centroides (en pixeles):

| | Rayado frame 2 | Payaso frame 2 |
|---|---|---|
| **Rayado frame 1** | 622 | **126** |
| **Payaso frame 1** | 464 | 350 |

El rayado del frame 1 está **mucho más cerca del payaso** del frame 2 que de sí mismo. Emparejando por cercanía, saldría todo mal. Por eso se empareja por **color y tamaño**, que no cambian.

---

## Qué tener en cuenta

- **Se usa la foto del fondo vacío** (`image (3).png`). Si no la tuvieras: el fondo de agua es de un color parejo; se puede armar una máscara de "no agua" por color, y las cosas fijas (algas, arena) se eliminan porque están en el mismo lugar en los dos frames (`abs(frame2 - frame1)` = 0 ahí).
- **Dos peces iguales** (mismo color y tamaño) se podrían confundir. Ahí sí convendría desempatar por cercanía o por la dirección en que nadan.
- **Peces superpuestos** forman un solo blob: el área no cuadra y no se emparejan (se puede detectar porque el área es mucho mayor).
- **Pez que entra o sale de la foto**: queda cortado, su área cambia → no se empareja (correcto: no aparece entero en los dos frames).
- La velocidad sale en **m/s** porque las fotos son cada 1 s; si cambiara `dt`, se divide por ese valor.
