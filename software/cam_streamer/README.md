# cam_streamer

Dueno de las camaras del robot (C++17, sin ROS ni OpenCV). Protocolo en `protocol.h`
(espejo en `software/pc/protocolo.py`); contrato en `docs/arquitectura_v2.md` §4.

- D415 (librealsense2): color 640x480 YUYV 30 fps (plano Y) + profundidad 424x240 Z16 6 fps.
- C270 (V4L2 mmap, `/dev/cam_rear`): 640x480 YUYV 30 fps (plano Y). Solo se abre mientras `CAM_SELECT` la pida
  (bit 1 de la máscara); en la fase 1 queda apagada y al pedirla tarda un momento en dar el primer cuadro.
- JPEG en gris con libjpeg-turbo (API libjpeg clasica), calidad 50 por defecto.
- Video: TCP 5600, un cliente (una conexion nueva reemplaza a la anterior); HELLO + FRAME, solo el ultimo cuadro.
- Local: socket Unix `/tmp/cam_streamer.sock`; envia DEPTH, recibe CAM_SELECT. Sin CAM_SELECT: D415 a 25 fps.

## Dependencias (apt)

    sudo apt install g++ cmake libjpeg-turbo8-dev   # (libjpeg-dev tambien sirve)
    # librealsense2 en la Pi viene de ROS Jazzy (/opt/ros/jazzy); si no, librealsense2-dev

## Compilar

    source /opt/ros/jazzy/setup.bash          # o -DCMAKE_PREFIX_PATH=/opt/ros/jazzy
    cmake -S software/cam_streamer -B build/cam_streamer -DCMAKE_BUILD_TYPE=Release
    cmake --build build/cam_streamer -j4

Solo pruebas en PC sin librealsense2: `-DCAM_STREAMER_NO_REALSENSE=ON`.

## Ejecutar

    source /opt/ros/jazzy/setup.bash          # deja librealsense2 en LD_LIBRARY_PATH
    build/cam_streamer/cam_streamer [--puerto 5600] [--socket /tmp/cam_streamer.sock]
        [--calidad 50] [--mitad] [--c270-dev /dev/cam_rear] [--c270-intrinsicos c270.yaml]
        [--sintetica]

- `--mitad`: decima 2x2 el plano Y a 320x240 (el HELLO ya informa tamano e intrinsecos escalados).
- `--c270-intrinsicos`: YAML o JSON con `fx`, `fy`, `cx`, `cy` (y opcional `width`, `height`); si falta, el HELLO lleva nulos.
- `--sintetica`: camaras falsas (gradiente) para probar sin hardware.
- Cada 5 s imprime en stderr fps enviados y tamano medio de JPEG por camara. Ctrl+C / SIGTERM cierran limpio.
- `t_captura_ns` es CLOCK_MONOTONIC; D415: instante de llegada del cuadro al proceso; C270: sello del driver.
- `frame_id` cuenta cuadros capturados, asi que los saltos reflejan la decimacion.

Receptor en el PC: `python3 software/pc/receptor_video.py <ip> [--ver] [--grabar dir]`.
