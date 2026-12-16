# La receta: ¿blobs, template o líneas?

> Funciones: [[vision_funciones]] · Teoría: [[Visión]] · Ejemplo resuelto: [[practica_dados]]

Antes de escribir una línea de código, contestá **una pregunta**:

> **¿Qué propiedad de lo que busco NO cambia en mis imágenes?**

Esa propiedad es lo que vas a medir, y define el método.

| Lo que no cambia es... | Método | Ejemplo |
|---|---|---|
| **El aspecto exacto** (mismos pixeles: tamaño, giro y perspectiva iguales) | **Template matching** | Buscar un "0" en un cartel ya enderezado |
| **La forma o la cantidad** (cuántos, qué tan grandes, redondos o alargados, uno dentro de otro) | **Blobs** | Contar monedas, contar los puntos de un dado, encontrar piezas en una cinta |
| **Que hay bordes rectos** (lados, calles, cartel, mesa) | **Líneas (Hough)** | Encontrar las esquinas de un cartel, el borde de una mesa |

Muchas veces se **combinan**: Hough para encontrar un plano → homografía para enderezarlo → template matching adentro (es exactamente `vision3.m`).

---

## Árbol de decisión

```
¿Se puede separar el objeto del fondo con un umbral (por brillo o color)?
│
├── SÍ ─► ¿Me alcanza con contar / medir / ubicar?          ─► BLOBS
│         ¿El objeto puede estar rotado o deformado?         ─► BLOBS
│         ¿Necesito distinguir objetos por forma?            ─► BLOBS (aspecto, circularidad)
│
└── NO (el objeto no se separa limpio del fondo)
    │
    ├── ¿El objeto tiene bordes rectos y eso me alcanza?     ─► LÍNEAS (Hough)
    │
    └── ¿Tengo una imagen de ejemplo del objeto y aparece
        igual (tamaño, giro, perspectiva) en la escena?       ─► TEMPLATE MATCHING
        │
        └── ¿Aparece rotado / escalado / en perspectiva?
            ├── Si es un plano con 4 esquinas: Hough + homografía, después template
            └── Si no: puntos clave (SIFT/SURF) — fuera de lo que vimos con código
```

---

## 1. Blobs

**Cuándo:** el objeto se distingue del fondo por brillo o color, y lo que te interesa es **cuántos hay, dónde están, qué tan grandes son, qué forma tienen o qué hay adentro de qué**.

**Por qué funciona con rotación:** el área, la cantidad, el aspecto `b/a`, la circularidad y la jerarquía **no cambian** si el objeto gira.

**Cómo encararlo:**
1. **Gris** (`imono`) o una máscara de **color** si el objeto se distingue por color (ej. `(R > 0.5) & (G < 0.3)` para rojo).
2. **Suavizar** con `iconv(g, kgauss(1))` si hay ruido o líneas finas con huecos.
3. **Umbral:** a ojo con `ithresh`, automático con `otsu`, o local con `niblack` si la iluminación es despareja. Decidí la **polaridad**: lo que te interesa tiene que valer 1.
4. **Limpiar** (si tenés las funciones de morfología): `iopen` saca puntitos sueltos, `iclose` tapa agujeros.
5. **`iblobs`** y **filtrar** por área (descartar ruido), por `touch` (descartar lo cortado por el borde), por `class`.
6. **Medir:** `[b.area]`, `[b.uc]`, `[b.vc]`, `[b.theta]`, `[b.aspect]`, `[b.parent]`.
7. **Decidir** con reglas simples (si el área está entre X e Y, es una moneda de 1 peso).

**Ejemplos:** contar monedas, clasificar piezas (redondas vs. alargadas), pick and place (centroide + orientación), contar los puntos de un dado ([[practica_dados]]), contar agujeros (jerarquía).

**Falla cuando:**
- Los objetos **se tocan** (se fusionan en un blob) → erosionar o mejorar el umbral.
- El fondo **no es parejo** → `niblack` o recortar la zona.
- Lo que distingue a los objetos es un **dibujo interno** (letras, logos) y no la forma → template.

Teoría: [[Visión#Segregación|Segregación]], [[Visión#Blobs|Blobs]], [[Visión#Momentos|Momentos]]. Funciones: [[vision_funciones#13. Blobs|Blobs]].

---

## 2. Template matching

**Cuándo:** tenés una **imagen de ejemplo** del objeto (el template) y el objeto aparece en la escena **igual**: mismo tamaño, sin rotar, misma perspectiva. Sirve para objetos que no se definen bien por forma simple: letras, números, logos, símbolos.

**Cómo encararlo:**
1. **Gris** y, si hace falta, **enderezar/escalar** la escena para que el objeto aparezca como en el template.
2. **Recortar el template**: `T = im(f1:f2, c1:c2)`. Dimensiones **impares**.
3. **Achicar** las imágenes si son grandes (filtrando antes: `iconv` con `kgauss`, después `1:k:end`). `isimilarity` es lenta.
4. `S = isimilarity(T, im)` (por defecto ZNCC: tolera cambios de brillo).
5. `S(isnan(S)) = 0;` y buscar picos: `[val, pos] = peak2(S, 'npeaks', N)` o `max(S(:))` + `ind2sub`.
6. **Decidir:** aceptar solo picos con `val` alto (ej. > 0.8) y separados entre sí.
7. **Verificar** dibujando: `idisp(im); hold on; plot(pos(1,:), pos(2,:), 'r*')`.

**Si el objeto puede estar rotado:** repetir con el template rotado (`irotate`, con margen y `'extrapval'`), y quedarse con el mejor. Funciona **solo si el giro es en el plano de la imagen**.

**Falla cuando:**
- Cambia la **perspectiva** (el objeto está visto desde otro ángulo en 3D). Ejemplo concreto: los dados de [[practica_dados]].
- Cambia mucho el **tamaño** (habría que probar varias escalas).
- El fondo dentro del template cambia (el template cuadrado incluye fondo).

Teoría: [[Visión#Comparación|Comparación]]. Funciones: [[vision_funciones#7. Template matching|Template matching]].

---

## 3. Líneas (Hough)

**Cuándo:** lo que te interesa son **bordes rectos**: los lados de un cartel, una calle, una mesa, una cinta transportadora. También para encontrar **esquinas** (como intersección de rectas) y después enderezar con una homografía.

**Cómo encararlo:**
1. **Gris + bordes:** `ksobel` (o gaussiano + `[-1/2 0 1/2]`) → magnitud `sqrt(Gh.^2 + Gv.^2)`.
2. **Umbral** de la magnitud (`>`, elegido con `ithresh`) → imagen **binaria** de bordes.
3. **Recortar** la zona de interés (menos rectas del fondo).
4. `h = Hough(bordes)`, ajustar `h.suppress` (rectas repetidas) y `h.houghThresh` (rectas débiles). Mirar `mesh(h.A)`.
5. `h.lines` da `rho` y `theta` de cada recta. Elegir las que sirven.
6. Si querés esquinas: dibujar cada recta (`generarlinea`), sumarlas, `== 2` → intersecciones → `find`.
7. Si querés enderezar: `homography` + `homwarp`.

**Falla cuando:**
- Los bordes son **curvos**.
- Hay **muchísimas rectas** en el fondo (recortar y subir `houghThresh`).
- Los bordes están cortados (umbral de bordes muy alto) → la recta junta pocos votos.

Teoría: [[Visión#Detección de líneas|Detección de líneas]], [[Visión#Transformación de Hough|Hough]]. Funciones: [[vision_funciones#5. Detección de rectas con Hough|Hough]].

---

## 4. Pasos comunes a todos (no saltear)

1. `idouble` / `iread(..., 'double')` antes de hacer cuentas.
2. `imono` salvo que el color sea la clave.
3. **Mirar cada paso** con `idisp` y frenar con `input`.
4. **Recortar** la zona de interés si se puede.
5. **Filtrar antes de derivar** y **filtrar antes de achicar**.
6. Elegir umbrales **mirando** (`ithresh`, histograma), no adivinando.
7. **Validar** el resultado (¿tiene sentido el número? ¿está dentro del rango posible?).
8. **Chequear la indexación** (fila/columna vs. u/v) cuando pasás puntos de una función a otra: [[vision_funciones#Indexación imagen vs. indexación matemática|indexación]].

---

## 5. Casos típicos de parcial

| Enunciado | Método | Por qué |
|---|---|---|
| "Contar cuántos tornillos hay en la bandeja" | Blobs | Contar = cantidad de blobs |
| "Indicar posición y orientación de cada pieza para que el robot la agarre" | Blobs | Centroide `(uc, vc)` + `theta` |
| "Separar piezas redondas de cuadradas" | Blobs | Circularidad (1 vs. π/4) o aspecto |
| "¿Qué número salió en el dado?" (foto cenital) | Blobs | Contar puntos de la cara |
| "¿Cuál de estos dados es?" (3 caras, en perspectiva) | Blobs + jerarquía | Puntos por cara + orden ([[practica_dados]]) |
| "Encontrar el logo/la letra X en la imagen" | Template | Lo que lo define es el dibujo, no la forma |
| "Leer un cartel visto en perspectiva" | Hough + homografía + template | `vision3.m` |
| "Detectar el borde de la mesa / el carril" | Hough | Son rectas |
| "Detectar qué se movió" | Resta de imágenes (diádica) + blobs | `vermovimiento` + blobs para ubicar |
| "La iluminación es despareja y Otsu no separa" | Niblack (umbral local) | El umbral sigue a la iluminación |
