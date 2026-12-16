---
tags: [automacion, teoria, vision]
fuente: "Clases de Rodolfo (VISION 1–4) · notas Visión, la_receta, vision_funciones"
---
# T11 · Visión artificial: mapa de estudio

> [!abstract] Para qué está esta nota
> La teoría de visión ya está desarrollada en tus notas [[Visión]], [[la_receta]] y [[vision_funciones]]. Esta nota **no la repite**: ordena los temas en el orden en que se usan y marca **cuáles aparecen en el TP Final**.

← [[T10 Estabilidad Lyapunov y LaSalle]] · ↑ [[00 Índice Automación Industrial|Índice]]

---

## 1. El hilo: de la foto a un número para el robot
```mermaid
flowchart LR
  F[Foto RGB] --> P[Preproceso<br/>gris, suavizado]
  P --> S[Separar objeto/fondo<br/>umbral, Otsu, color]
  S --> M[Limpiar<br/>morfología]
  M --> B[Blobs<br/>área, centroide, orientación]
  B --> G[Geometría<br/>homografía: px → mm]
  G --> R[Coordenadas para el robot]
```
Un robot no puede recibir miles de píxeles en su lazo: la visión tiene que **reducir la imagen a pocos números** (posición $x,y$ y ángulo de cada pieza).

## 2. Temas, en orden de estudio
| # | Tema | Dónde está | ¿En el TP Final? |
|---|---|---|---|
| 1 | Imagen, histograma, funciones monádicas, umbral | [[Visión#Histograma]], [[Visión#Función threshold]] | ✅ umbral |
| 2 | Funciones diádicas (resta, máscara) | [[Visión#Función diádica]] | ✅ resta con la mesa vacía |
| 3 | Kernels, convolución, gaussiano, mediana | [[Visión#Convolución]], [[Visión#Filtrado por convolución]] | ✅ suavizado gaussiano |
| 4 | Bordes (Sobel, DoG, LoG) | [[Visión#Detección de bordes]] | ✅ Sobel |
| 5 | Template matching (SAD, NCC, ZNCC) | [[Visión#Comparación]] | ✅ piezas que se tocan |
| 6 | Morfología (erosión, dilatación, apertura, cierre) | [[Visión#Morfología]] | ✅ borrar la grilla, tapar huecos |
| 7 | Warping y **homografía** | [[Visión#Homografía]] | ✅ calibración cámara → plancha (plancha → robot es un ajuste afín) |
| 8 | Momentos (área, centroide, orientación) | [[Visión#Momentos]] | ✅ centro de cada pieza (son discos: no hace falta el ángulo) |
| 9 | Otsu, Niblack | [[Visión#Método de Otsu]], [[Visión#Método de Niblack]] | ✅ Otsu para las piezas (para los objetos, umbral fijo) |
| 10 | Segmentación y blobs | [[Visión#Segmentación]], [[Visión#Blobs]] | ✅ contornos |
| 11 | Hough (rectas) | [[Visión#Transformación de Hough]] | — |
| — | Color: espacio HSV (tono H, saturación S) | [[vision_funciones]] | ✅ mesa azul / escalera roja |
| 12 | Visión 3D, stereo | [[Visión#Visión stereo]] | parcialmente: corrección de **paralaje** |

**Para decidir el método** ante un problema nuevo: [[la_receta]] (¿lo que no cambia es el aspecto, la forma o los bordes rectos?).

## 3. Las 4 fórmulas que conviene tener a mano
- Centroide: $u_c=M_{10}/M_{00}$, $v_c=M_{01}/M_{00}$.
- Orientación del blob: $\theta=\tfrac12\operatorname{atan2}(2\mu_{11},\;\mu_{20}-\mu_{02})$ (eje del autovector mayor de la matriz de inercia).
- Homografía: $[\tilde u'\;\tilde v'\;w]^T=H[u\;v\;1]^T$, $u'=\tilde u'/w$; 8 incógnitas → **mínimo 4 puntos** (no 3 alineados, en un mismo plano).
- Stereo: $Z=fb/d$.

## 4. Cómo se conecta con el resto de la materia
- La homografía es el mismo truco de **coordenadas homogéneas** de [[T01 Descripciones espaciales#4. Transformación homogénea rotación + traslación en una sola matriz|T01]] (agregar un 1 y dividir por $w$).
- La visión entrega posiciones en mm → la [[T03 Cinemática inversa|cinemática inversa]] las convierte en ángulos → las [[T06 Trayectorias|trayectorias]] y el [[T08 Control no lineal y cartesiano|control]] llevan el robot hasta ahí.
- Todo el pipeline aplicado: [[TP Final explicado#5. Parte 3 Visión paso a paso]].
