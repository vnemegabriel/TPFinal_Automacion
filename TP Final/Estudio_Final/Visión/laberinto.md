# Laberinto: ruta del robot hasta una puerta

> Código: `Laberinto/laberinto.m` (+ `robot_template.png`) · Funciones: [[vision_funciones]] · Teoría: [[Visión]] · Cómo elegir el método: [[la_receta]]

## El enunciado, en corto

Una cámara ve desde arriba un depósito armado como una **grilla**:
- **estanterías** (cuadrados marrones): no se puede pasar,
- **piso vacío** (gris claro): se puede pasar,
- **productos caídos** (dibujos variados): se puede pasar y hay que **juntarlos todos**,
- **el robot** (siempre uno, en cualquier lugar),
- **4 puertas** a la izquierda (rojo, azul, amarillo, verde, siempre en el mismo orden).

**Entrada:** la imagen y la puerta pedida (ej. `'amarillo'`).
**Salida:** la imagen con una **línea roja** de la ruta más corta que junta todos los productos y llega a la puerta, o el texto **"todas las rutas están bloqueadas"**.

---

## La idea (conceptual)

**1. La imagen es un tablero.** No hace falta analizar pixel por pixel: el depósito es una grilla de **9 filas × 15 columnas** de casilleros iguales. Si sé dónde está cada casillero, alcanza con **mirar el centro de cada uno** y decidir qué hay: estantería, piso u objeto. Así la imagen se convierte en una **matriz chica de números** (el "mapa"), como un tablero de ajedrez.

**2. Cada cosa se reconoce con la herramienta que mejor la describe:**

| Qué | Cómo lo reconozco | Por qué |
|---|---|---|
| Estantería | **Color** (máscara de marrón) | Siempre es del mismo color y llena el casillero |
| Piso | **Color** (gris claro parejo) | Siempre igual |
| Objeto (robot o producto) | "Ni marrón ni piso" | Los productos cambian de forma y tamaño: no puedo describirlos, pero sí sé que *no son* piso ni estantería |
| Robot | **Template matching** contra un recorte del robot | El robot es **siempre el mismo dibujo**, solo cambia de lugar → caso ideal para template |
| Puerta | **Color** de la franja izquierda | Cada puerta es un color puro |

**3. La ruta más corta en un tablero se calcula "derramando agua".** Desde el robot, el agua moja primero los 4 vecinos (distancia 1), después los vecinos de esos (distancia 2), y así. Las estanterías no se mojan. Cuando el agua llega a un casillero, sé **a cuántos pasos está** y **de dónde vino**: siguiendo ese rastro hacia atrás obtengo el camino. Esto se llama **BFS** (búsqueda en anchura) y siempre da el camino más corto en una grilla.

**4. Juntar todos los productos = probar todos los órdenes.** Con 2 productos hay 2 órdenes (A→B o B→A); con 3, 6 órdenes; con 4, 24. Para cada orden sumo las distancias robot → producto → producto → ... → puerta y me quedo con el más corto. Si alguna distancia es infinita (el agua nunca llegó), ese orden es imposible; si **todos** son imposibles: "todas las rutas están bloqueadas".

**5. Dibujar:** paso los casilleros del camino a coordenadas de pixel (el centro de cada uno) y pinto una línea roja sobre la imagen.

```
imagen ──► mapa 9x15 ──► robot / productos / puerta ──► distancias (BFS)
                                                            │
             imagen con línea roja ◄── camino ◄── mejor orden (todas las permutaciones)
```

---

## Paso a paso

### Paso 0: datos y geometría de la grilla
```matlab
im     = idouble(iread('image.png'));
puerta = 'amarillo';
u0 = 43;   v0 = 17;            % esquina superior izquierda de la grilla
nf = 9;    nc = 15;            % filas y columnas
cw = (888 - 43) / nc;          % ancho de un casillero (~56 px)
ch = (522 - 17) / nf;          % alto (~56 px)
cu = @(c) u0 + (c - 0.5) * cw; % centro (u) de la columna c
cv = @(f) v0 + (f - 0.5) * ch; % centro (v) de la fila f
mr = 22;                       % miro un cuadrado de 45x45 en el centro de cada casillero
```
- Los números (43, 888, 17, 522) son los bordes de la grilla, medidos con el cursor de `idisp` sobre la imagen vacía. El enunciado dice que **el fondo es siempre el mismo**, así que la grilla no cambia.
- `cu` y `cv` son **funciones anónimas** (`@(c) ...`): una "mini función" de una línea. `cu(3)` da el centro horizontal de la columna 3.
- Ojo con la indexación: `cu` da **u** (columna) y `cv` da **v** (fila). Para leer la imagen: `im(v, u)` ([[vision_funciones#Indexación imagen vs. indexación matemática|indexación]]).

### Paso 1: leer cada casillero → mapa
```matlab
for f = 1:nf
    for c = 1:nc
        vv = round(cv(f)) + (-mr:mr);   uu = round(cu(c)) + (-mr:mr);   % recorte 45x45
        r = R(vv,uu);  g = G(vv,uu);  b = B(vv,uu);
        marron = (r > 0.5) & (g > 0.25) & (g < 0.5) & (b < 0.2);
        piso   = abs(r-0.93) < 0.06 & abs(g-0.93) < 0.06 & abs(b-0.93) < 0.06;
        if mean(marron(:)) > 0.5              -> 0  (estantería)
        elseif mean(~piso(:) & ~marron(:)) > 0.02 -> 2  (objeto)
        else                                   -> 1  (piso)
```
- `round(cv(f)) + (-mr:mr)` arma los índices de un recorte de 45 pixeles centrado en el casillero.
- `marron` y `piso` son **máscaras de color** ([[vision_funciones#10. Cómo manipular fotos en MATLAB|máscaras]]): para cada pixel, true si su color es "marrón" o "gris del piso".
  - Marrón de la estantería: R ≈ 0.71, G ≈ 0.37, B ≈ 0.02.
  - Piso: los tres canales ≈ 0.93.
- `mean(máscara(:))` = **fracción** de pixeles que cumplen. Si más de la mitad es marrón → estantería. Si más del 2% no es ni piso ni marrón → hay un objeto (el robot o un producto, aunque sea chico como el pato).

Resultado para la imagen de ejemplo (0 = estantería, 1 = piso, 2 = objeto):
```
0 0 0 0 0 0 0 0 0 0 0 0 0 0 1
1 1 1 1 1 0 0 0 1 1 1 1 1 0 1
0 0 0 0 1 0 0 0 1 0 0 0 1 0 1
1 1 1 0 1 0 0 0 1 0 0 0 1 0 1
0 0 1 0 1 1 1 1 1 0 0 0 1 0 1
1 2 1 1 1 0 0 0 1 2 1 1 1 2 1     <- pato, ratón y robot
0 0 1 0 0 0 0 0 0 0 0 0 0 0 1
1 0 1 1 1 1 1 1 1 1 1 1 0 0 1
0 0 1 0 0 0 0 0 0 0 0 1 0 0 1
```

### Paso 2: ¿cuál objeto es el robot? → template matching
```matlab
robot_T = imono(idouble(iread('robot_template.png')));   % recorte 45x45 del robot
[fo, co] = find(mapa == 2);                               % casilleros con objeto
for k = 1:numel(fo)
    parecido(k) = zncc(gris(vv,uu), robot_T);             % mismo recorte 45x45
end
[~, kr] = max(parecido);          % el más parecido es el robot
```
- `robot_template.png` es el robot recortado **una vez** de la imagen de ejemplo (está en la carpeta). Como el robot siempre es el mismo dibujo, sirve para cualquier imagen.
- `zncc` compara dos recortes **del mismo tamaño** y da un número entre -1 y 1 (1 = idénticos). No hace falta `isimilarity` (que desliza el template por toda la imagen): ya sé dónde están los objetos, solo pregunto "¿cuál se parece al robot?".
- Todos los demás objetos son **productos**.
- Teoría: [[Visión#Comparación|template matching]] · [[la_receta]] (el robot es el caso típico de template: siempre aparece igual).

### Paso 3: ¿en qué fila está la puerta pedida? → color
```matlab
px = squeeze(im(round(cv(f)), 21, :))';     % color [R G B] en u = 21 (franja de las puertas)
case 'amarillo', es = px(1) > 0.8 && px(2) > 0.8 && px(3) < 0.3;
```
- Para cada fila miro el pixel de la franja izquierda (u = 21). El que tiene el color pedido es la puerta.
- `squeeze` saca las dimensiones de tamaño 1: `im(v, u, :)` es 1×1×3 y queda un vector de 3.
- Amarillo = mucho rojo + mucho verde + poco azul.
- El casillero de salida es **(fila de la puerta, columna 1)**.

### Paso 4: distancias con BFS ("derramar agua")
```matlab
libre = mapa > 0;                 % se puede pisar: piso, productos y robot
[D, prev] = bfs(libre, inicio);   % una vez desde el robot y una desde cada producto
```
Cómo funciona `bfs` (al final del script):
1. `D` arranca toda en `Inf` ("no llegué") salvo el inicio, que vale 0.
2. Una **cola** de casilleros por visitar arranca con el inicio.
3. Saco el primero de la cola, miro sus **4 vecinos** (arriba, abajo, izquierda, derecha). Si el vecino está dentro del tablero, es libre y todavía vale `Inf`:
   - su distancia = la mía + 1,
   - anoto en `prev` **de dónde vine** (para después reconstruir el camino),
   - lo agrego al final de la cola.
4. Repito hasta vaciar la cola.

Como la cola procesa primero todo lo que está a distancia 1, después todo lo de distancia 2, etc., **la primera vez que llego a un casillero es por el camino más corto**.

Ejemplo chico (`#` = estantería, números = distancia desde R):
```
 R  1  2  #          
 1  #  3  4
 2  3  4  5
```

### Paso 5: probar todos los órdenes de productos
```matlab
ordenes = perms(1:K);             % ej. K=2 -> [2 1; 1 2]
for cada orden:
    largo = D_robot(prod1) + D_prod1(prod2) + ... + D_ultimo(salida)
me quedo con el menor
```
- `perms(1:K)` da todas las permutaciones: cada fila es un orden posible.
- Gracias a que guardé un mapa de distancias **desde cada punto**, sumar un orden es solo leer números.
- Si el mejor largo es `Inf` → **"todas las rutas están bloqueadas"**.
- Con muchos productos crece rápido (8 productos → 40 320 órdenes, todavía anda; 10 → 3.6 millones, ya es lento).

### Paso 6: reconstruir el camino
```matlab
tramo = reconstruir(prev{desde}, destino, size(libre));
```
Desde el destino, sigo `prev` hacia atrás ("¿de dónde vine?") hasta llegar al inicio. Pego los tramos robot → producto → ... → puerta.
- `sub2ind` / `ind2sub` convierten entre (fila, columna) y un solo número (índice lineal), que es como se guarda en `prev`.

### Paso 7: dibujar la línea roja
```matlab
u = cu(camino(:,2));   v = cv(camino(:,1));      % centros de los casilleros
u = [u; 21];           v = [v; cv(fila_puerta)]; % último tramo: hasta la puerta
for cada tramo:
    us = round(linspace(u(s), u(s+1), n));  vs = round(linspace(v(s), v(s+1), n));
    salida_im(vs+t, us+t, :) = rojo;              % t = -1, 0, 1 -> 3 px de grosor
```
- `linspace` arma `n` puntos equiespaciados entre los dos centros.
- Pinto esos pixeles de rojo **en la imagen** (no solo con `plot`): así la salida es realmente "la imagen con la línea".

---

## Resultados (probado en Octave con el toolbox de Corke)

**Puerta amarilla** (imagen de ejemplo): 15 casilleros. Robot → ratón → sube a la fila 5 para esquivar las estanterías → baja → pato → puerta. Coincide con la solución del enunciado.

![[laberinto_amarillo.png]]

**Puerta roja**: 25 casilleros. Junta el pato y **vuelve sobre sus pasos** para subir a la puerta roja (es más corto que cualquier alternativa).

![[laberinto_rojo.png]]

**Puerta verde**: "todas las rutas están bloqueadas". El casillero de la puerta verde (fila 8, columna 1) está rodeado de estanterías arriba, abajo y a la derecha.

**Imagen de prueba propia** (robot movido arriba, 4 productos, puerta azul): junta los 4 y llega a la azul.

![[laberinto_prueba.png]]

---

## Qué tener en cuenta

- **Se asume la misma grilla** (mismo fondo, como dice el enunciado). Si cambiara, habría que detectar las líneas de la grilla (por ejemplo, con Hough o buscando las filas/columnas oscuras).
- **Un producto marrón** se confundiría con una estantería (el criterio es el color). Si pasara, se puede agregar un template del cuadrado de estantería y comparar con `zncc`, igual que con el robot.
- **El robot tiene que estar en un casillero**, no entre dos.
- El camino se mide en **casilleros** (pasos arriba/abajo/izquierda/derecha), no en pixeles.
