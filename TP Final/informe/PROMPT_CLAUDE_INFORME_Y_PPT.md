# Instrucciones para delegar a Claude el armado del Informe y la Presentación (PPT)

> Copiá/pasá este archivo junto con la carpeta `TP Final/` a Claude para generar el **informe técnico** y la **presentación oral (PPT)** del Examen Final de **22.90 Automación Industrial (ITBA)**.

---

## 1. Contexto y Consigna
- **Materia:** 22.90 Automación Industrial — Examen Final Diciembre 2026 (ITBA).
- **Consigna oficial:** leer `TP Final/Examen Final Diciembre 2026.pdf`.
- **Sistema:** Brazo robótico colaborativo **Dobot Magician E6** (Laboratorio de Mecatrónica ITBA) + ventosa eléctrica de vacío (`ES01`, conectada a `ToolIO` / `ToolDO(1)`) + cámara cenital (OpenCV) + plancha de corte verde DASA.
- **Tarea:** Detectar mediante visión por computadora 3 bloques en posiciones aleatorias sobre la mesa de corte y apilarlos secuencialmente uno encima del otro en un cuadrado objetivo de `4×4 cm` ubicado en una esquina, sin colisiones.
- **Aclaración técnica obligatoria para la cátedra:** La consigna menciona *"seis actuadores (cinco ejes y un gripper)"*, pero el **Dobot Magician E6** es un cobot de **6 ejes revolutos (`J1`–`J6`) + gripper de vacío = 7 actuadores**. Todo el modelado y control se construyó en 6 GDL exactos a partir del **URDF oficial de Dobot** (`TP Final/urdf/me6_robot.urdf`).

---

## 2. Archivos fuente del proyecto que Claude debe leer
1. `TP Final/GUIA_PASO_A_PASO.md` — resumen completo de arquitectura, tabla DH exacta del URDF, flujo de trabajo y marco teórico.
2. **MATLAB (Partes 1 y 2 — 3 archivos):**
   - `TP Final/matlab/dobot_e6.m` (modelo `SerialLink` RTB v10.4 + URDF oficial + límites seguros + `q_home`).
   - `TP Final/matlab/parte1_caracterizacion.m` (validación FK vs URDF `< 0.003 mm`, FK→IK, espacio de trabajo 3D y **modelo simbólico** de sensibilidad a errores de medida).
   - `TP Final/matlab/parte2_trayectorias.m` (planificación `jtraj`/`ctraj`, evasión de obstáculos y simulación de apilado).
   - Figuras listas para insertar: `TP Final/matlab/figuras/*.png`.
3. **Python (Parte 3 + Gemelo Digital — 3 archivos):**
   - `TP Final/python/vision.py` (calibración interactiva por homografía de 4 esquinas tolerante a cambios de cámara entre testeos + detección modular `adaptive_contour`, `background_diff`, `hsv_color`).
   - `TP Final/python/dobot_pick_place.py` (configuración central `CFG`, controlador seguro sobre `DobotTCP 1.2.0`, `--check-dh`, `--sim`, `--live`).
   - `TP Final/python/gemelo_digital.py` (gemelo digital con servidor TCP Dobot V4 en `127.0.0.1:29999`, cinemática URDF, trayectorias quínticas/cartesianas, texturas reales desde `fotos_piezas/`, edición interactiva y `--self-test` aprobado 10/10 semillas + 4 tests negativos).
4. **Fotos reales del laboratorio y piezas:** `TP Final/fotos_piezas/IMG_2029.jpg`..`IMG_2032.jpg` (y las fotos/capturas finales que agregue el grupo tras la corrida en el lab).

---

## 3. Restricción teórica estricta (Temario del Segundo Parcial — Craig caps. 7, 9, 10, 11 + Apéndice A1)
**No introducir teoría fuera del temario de la materia.** Fundamentar exclusivamente con:
1. **Generación de trayectorias (Craig cap. 7):**
   - Espacio articular (`jtraj` / `MovJ`): polinomios **quínticos** reposo-a-reposo $\theta(s) = \theta_0 + (\theta_f - \theta_0)(10s^3 - 15s^4 + 6s^5)$ con velocidad y aceleración nulas en bordes (sin saltos de aceleración ni picos de *jerk*).
   - Espacio cartesiano (`ctraj` / `MovL`): interpolación en línea recta con orientación continua para descenso/ascenso vertical; verificación de los **3 problemas geométricos de Craig §7.3** (puntos intermedios inalcanzables — ej. radio mínimo real `r ≥ 215 mm` por límite `J3 = -154°`, cercanía a singularidades $\dot{\Theta} = J^{-1}\nu$, y cambios de configuración).
2. **Control lineal, no lineal y estabilidad (Craig caps. 9–10 + Apéndice A1):**
   - Alta relación de reducción ($\eta \gg 1$, inercia efectiva $I + \eta^2 I_m$ aproximadamente constante) y lazo cerrado industrial PD/PID por articulación + compensación de gravedad $\tau = K_p E - K_d \dot{\Theta} + \hat{G}(\Theta)$.
   - Estabilidad asintótica global en regulación demostrada por **Lyapunov + Krasovski–LaSalle** (Craig ej. 10.6): $v = \frac{1}{2}\dot{\Theta}^T M\dot{\Theta} + \frac{1}{2} E^T K_p E > 0$, $\dot{v} = -\dot{\Theta}^T K_d \dot{\Theta} \le 0$ usando $\frac{1}{2}\dot{\Theta}^T \dot{M}\dot{\Theta} = \dot{\Theta}^T V$.
3. **Control de fuerza y contacto (Craig cap. 11):**
   - Restricciones naturales en el contacto normal ($\hat{Z}$) vs libertad tangencial $(\hat{X}, \hat{Y})$; rol de la **compliancia pasiva** de la copa de silicona de la ventosa `ES01` para absorber tolerancias en $\hat{Z}$ sin sensor de fuerza activo.

---

## 4. Entregables solicitados a Claude

### A. Informe técnico (Markdown o LaTeX listo para exportar a PDF)
Estructura sugerida (clara, concisa y rigurosa):
1. **Introducción y objetivos** (incluyendo aclaración 6 GDL + ventosa y uso del URDF oficial).
2. **Parte 1 — Caracterización y modelado cinemático (MATLAB):** tabla DH exacta del URDF, validación FK vs URDF y FK→IK, espacio de trabajo y límites seguros (`r ≥ 215 mm` en pick vertical), modelo simbólico y análisis de sensibilidad a errores geométricos (con figuras de `matlab/figuras/`).
3. **Parte 2 — Planificación de trayectorias y simulación Pick & Place (MATLAB):** perfiles quínticos (`jtraj`) vs cartesianos (`ctraj`), postura de reposo `q_home`, evasión de colisiones, chequeo de §7.3 y simulación de apilado.
4. **Parte 3 — Visión por computadora y control en Python:** calibración por homografía (4 esquinas, robusta ante movimiento de cámara), pipeline de segmentación (`adaptive_contour`, `background_diff`, `hsv_color`), arquitectura modular de los 3 scripts y máquina de estados segura del Pick & Place.
5. **Gemelo Digital y validación offline:** servidor TCP Dobot V4 (`127.0.0.1:29999`), texturas reales de piezas/plancha DASA, resultados de `--self-test` (10/10 semillas, error medio `0.37 mm`, 0 colisiones, 4 tests negativos de seguridad).
6. **Resultados experimentales en el laboratorio** *(dejar tabla/espacio marcado `[COMPLETAR CON DATOS DEL LAB]` para `z_table_mm`, `block_mm`, salida de `--check-dh`, error de calibración y observaciones de la corrida real)*.
7. **Conclusiones y mejoras futuras.**

### B. Presentación Oral (PPT — 10 a 12 diapositivas)
- Estilo limpio, técnico, poco texto por slide y foco visual (figuras de `matlab/figuras/`, diagrama de bloques de la arquitectura MATLAB + Python + Gemelo Digital, captura de `debug_live.png`, y espacio para foto/video del Dobot físico).
- Incluir guion breve de notas del orador (30–45 s por slide) para defensa grupal ante los docentes Rodolfo Arias, Federico Sofio Avogadro y Alejandro S. Ghersin.
- **Recordatorio de entrega:** enviar PPT + carpetas `matlab/`, `python/` y `urdf/` por mail antes de comenzar la exposición.
