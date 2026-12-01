"""Arranca robot_core.

En la Pi:   python3 -m robot_core [--dry-run]          (con ROS cargado; lo hace robot-core.service)
En el PC:   python -m robot_core --sin-ros --sin-voz   (odometría simulada, sin ROS)
"""
import argparse
import logging
import signal
import sys

from .app import Robot
from .camaras import RUTA, ClienteStreamer
from .protocolo import PUERTO_CONTROL
from .servidor import ServidorControl
from .voz import CARPETA, DISPOSITIVO, Voz


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument("--puerto", type=int, default=PUERTO_CONTROL)
    ap.add_argument("--sin-ros", action="store_true", help="odometría simulada (prueba en el PC)")
    ap.add_argument("--dry-run", action="store_true", help="publica en cmd_vel_dry: las ruedas no se mueven")
    ap.add_argument("--sin-voz", action="store_true", help="solo escribe las frases en el log")
    ap.add_argument("--voz-dir", default=str(CARPETA))
    ap.add_argument("--altavoz", default=DISPOSITIVO, help="dispositivo de aplay (aplay -L)")
    ap.add_argument("--socket-camaras", default=RUTA, help='socket de cam_streamer ("" = no usar)')
    ap.add_argument("--registro", metavar="ARCHIVO", help="guarda un STATE por tick (jsonl)")
    a, resto = ap.parse_known_args()
    if resto and resto[0] != "--ros-args":
        ap.error(f"argumentos desconocidos: {resto}")
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s", stream=sys.stdout)

    voz = Voz(a.voz_dir, a.altavoz, activa=not a.sin_voz)
    camaras = ClienteStreamer(a.socket_camaras) if a.socket_camaras and not a.sin_ros else None
    robot = Robot(ServidorControl(a.puerto), voz, camaras, registro=a.registro)
    logging.getLogger("robot_core").info("control escuchando en TCP %d", robot.servidor.puerto)
    try:
        if a.sin_ros:
            from .adaptador_sim import BucleSimulado
            bucle = BucleSimulado(robot)
            signal.signal(signal.SIGTERM, lambda *_: bucle.parar())
            try:
                bucle.correr()
            except KeyboardInterrupt:
                pass
        else:
            from .adaptador_ros import correr
            correr(robot, a.dry_run)
    finally:
        robot.cerrar()
        voz.callar()


if __name__ == "__main__":
    main()
