"""Prueba de la camara USB: busca camaras, muestra la imagen en vivo y guarda fotos.

Uso:   python probar_camara.py          (busca la camara sola)
       python probar_camara.py 1        (usa la camara numero 1)

En la ventana:  ESPACIO = guardar foto (foto_lab_1.png, foto_lab_2.png, ...)
                q       = salir
"""
import sys
from pathlib import Path

import cv2

CARPETA = Path(__file__).resolve().parent


def abrir(indice: int):
    cap = cv2.VideoCapture(indice, cv2.CAP_DSHOW)   # CAP_DSHOW: mas rapido en Windows
    if not cap.isOpened():
        cap = cv2.VideoCapture(indice)
    if not cap.isOpened():
        return None
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
    ok, _ = cap.read()
    return cap if ok else None


def main() -> None:
    if len(sys.argv) > 1:
        indices = [int(sys.argv[1])]
    else:
        indices = [0, 1, 2, 3]
        print("Buscando camaras...")
        for i in indices:
            c = abrir(i)
            print(f"  camara {i}: {'SI' if c else 'no'}")
            if c:
                c.release()
        print("La de la notebook suele ser la 0 y la USB la 1. Si se ve la equivocada: python probar_camara.py 1")
    cap = next((c for c in (abrir(i) for i in indices) if c), None)
    if cap is None:
        print("No se encontro ninguna camara. Revisar el cable USB.")
        return
    n = 0
    print("ESPACIO = guardar foto, q = salir")
    while True:
        ok, frame = cap.read()
        if not ok:
            print("Se perdio la imagen.")
            break
        cv2.imshow("Camara (ESPACIO = foto, q = salir)", frame)
        tecla = cv2.waitKey(1) & 0xFF
        if tecla == ord("q"):
            break
        if tecla == ord(" "):
            n += 1
            ruta = CARPETA / f"foto_lab_{n}.png"
            cv2.imwrite(str(ruta), frame)
            print(f"Foto guardada: {ruta.name}  ({frame.shape[1]}x{frame.shape[0]})")
    cap.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
