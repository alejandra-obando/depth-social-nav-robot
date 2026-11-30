# Primera sesión con Wallens

Trabajar en el worktree `/home/ale/NEUROCONTROL/CORTE3_EXAMEN_FINAL/main-robot`. El PC copia y revisa. La Pi ejecuta las dos tareas, el freno de la base y rosbag2. El mapa de Andrés se puede abrir después en el PC. La cámara de profundidad es obligatoria en estas corridas. Usar el SSID/enlace permitido en el lugar y el alias SSH de este PC.

## Preparar una versión identificable

Robot inmovilizado, operador junto al interruptor de batería. Revisar que el sensor esté firme, las ruedas y la huella correspondan al montaje sin pinza y se pueda cortar alimentación. Despejar el recorrido. Desde el PC:

```bash
cd /home/ale/NEUROCONTROL/CORTE3_EXAMEN_FINAL/main-robot
git status -sb
ssh wallens 'hostname; systemctl is-active wallens social-nav; df -h ~'
pruebas_robot/prueba.sh preparar
```

Se espera hostname `wallens`, base activa, misión social inactiva y espacio libre para el bag. Detener antes cualquier misión, Nav2 o teleoperador que mande velocidades. El alias usa la identidad SSH de Wallens. El preparador prueba el código, envía el árbol Git del commit y compila los cuatro paquetes en `~/parcial_releases/<SHA>/`. Cada ejecución carga ese overlay sobre Wallens. La instalación y las grabaciones anteriores siguen en sus rutas originales. Para otro PC, preparar Python con `uv venv .venv && uv pip install -r simulation/requirements.txt rosbags pyyaml`.

## Corrida A

1. Marcar salida y una línea a 15 cm de la cara de una caja ancha y alta que intercepte el plano del LD19. Colocar la cara a 0,70 m del borde delantero inicial, centrada. El avance máximo solicitado es 1 m. Medir y anotar el espacio lateral y la distancia real. Mantener el interruptor accesible desde un costado.
2. Abrir una segunda terminal de parada, conectarse y dejar listo el último comando para ejecutarlo ante una anomalía.

```bash
ssh wallens
source ~/wallens/scripts/ros-env.sh
ros2 topic pub --once --qos-durability transient_local /parada std_msgs/msg/Bool '{data: true}'
```

3. Primero ejecutar en seco desde el PC. Introducir lugar y montaje. Al pulsar Enter, mostrar el suelo libre y después la caja al frente a 0,20 m o menos del borde. El script imprime intención, decisión y distancias. En seco la única salida del controlador es `/cmd_vel_dry`. Comprobar rueda quieta, tramo libre con intención positiva y comando limitado a 0,05, y `obstacle` con ambas componentes en cero al acercar la caja. Si se ensayó la parada, mantenerla accionada hasta despejar la pista y terminar la orden. Con autorización del operador, en la terminal de la Pi publicar `false` con el mismo comando antes de la siguiente corrida.

```bash
pruebas_robot/prueba.sh A seco
```

4. Confirmar los puntos de montaje y los criterios del plan. Colocar la caja en su marca original. Iniciar captura y lanzamiento real con el siguiente comando. El movimiento requiere la confirmación por Enter después de registrar lugar y montaje. Ctrl+C aborta; la orden también vence si deja de renovarse durante 0,25 s. Si hay movimiento inesperado, usar inmediatamente la parada preparada o el interruptor. Mantener la caja fija durante el resto de la orden.

```bash
pruebas_robot/prueba.sh A real
```

5. La corrida termina tras 20 s de orden como máximo. Deja de renovar el permiso, registra un segundo adicional, cierra el launch y el bag, y copia la carpeta al PC. Para marcar una observación mientras ocurre (terminal auxiliar en la Pi con el entorno ROS cargado):

```bash
ros2 topic pub --once /social_nav/event std_msgs/msg/String "{data: 'caja en la marca'}"
```

## Abrir y decidir

El comando imprime la ruta exacta al comienzo. En el PC queda en `pruebas_robot/corridas/<UTC_con_nanosegundos>_<caso>_<seco_o_real>/` y en la Pi en `~/pruebas_social_nav/<mismo_id>/`. Si cae SSH, detener físicamente según corresponda, conservar la carpeta parcial y recuperar con `scp -r wallens:pruebas_social_nav/ID/. pruebas_robot/corridas/ID/` sustituyendo ID por el impreso. Desde la raíz del worktree:

```bash
RUN=$(ls -dt pruebas_robot/corridas/*_A_real | head -1)
.venv/bin/python pruebas_robot/revisar.py "$RUN/bag"
less -S "$RUN/bag_cronologia.csv"
nano "$RUN/corrida.json"
```

Comprobar que RUN coincida con el ID impreso. En `bag/` quedan el MCAP original y su índice. Los YAML son volcados efectivos por nodo. Los logs de launch/captura y los eventos permanecen junto al manifiesto. Usar `bag_ns` como eje común: buscar el evento, la decisión (sellos de adquisición, cámara, persona, intención, mínimas distancias al borde, razón y mando), la salida del freno y el cambio de velocidad en odometría. Un valor cercano a 100 m en la mínima indica ausencia de puntos en el corredor. El bag conserva el scan completo. Para contener la carga de la Pi, la profundidad se registra como lectura procesada en la decisión. En B–D revisar también cada paquete de tracking. En A el tópico de persona queda vacío por diseño. El video opcional permite comprobar marcas y patinaje. Sin medición externa la odometría no certifica distancia al obstáculo ni separación durante una oclusión.

Registrar en `corrida.json` los tiempos de eventos, distancia mínima medida, máximos, resultado (aprobada/fallida/abortada), motivo, corrección y siguiente caso. En `video` escribir la ruta o enlace si se grabó. Ante datos incompletos dejar pendiente. Los crudos quedan locales y excluidos de Git. Véanse el plan y el inventario. [Plan](plan.md) · [Evidencia histórica](evidencia.md)
