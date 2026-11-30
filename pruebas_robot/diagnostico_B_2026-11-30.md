# Diagnóstico de seguimiento antes de B real

Corrida `20261130T152800897177597Z_B_real`, revisión `4bfcd81`.
Medición por SSH en la Pi durante aproximadamente 15 s útiles, con
Eduardo quieto, el AprilTag ID 0 visible a 1 m medido y el robot
esperando el Enter de habilitación. Se descartaron 2 s de descubrimiento.
Las 300 decisiones registraron `intent_timeout` y mando [0, 0].

| Señal | Resultado |
|---|---|
| D415, sellos de `color/camera_info` | 223 muestras. Intervalo mediano 67,2 ms, máximo 67,2 ms. |
| D415, sellos de `depth/camera_info` | 90 muestras. Intervalo mediano 166,7 ms, máximo 166,7 ms. |
| Tracker frontal | 108 paquetes, 103 válidos, 5 vencidos y cero `lost`. |
| Detecciones válidas | Intervalo entre sellos mediano 134,4 ms, máximo 201,6 ms. Intervalo máximo entre recepciones 245,5 ms. |
| Antigüedad de detecciones válidas al recibirlas | Mediana 110,1 ms, máximo 156,1 ms, desde el sello del fotograma al suscriptor de diagnóstico en la Pi. |
| Antigüedad del último sello de persona al decidir | Mediana 184,0 ms y máximo 334,6 ms. 24 de 300 decisiones superaron 250 ms y quedaron en `stale`. |

Durante esta ventana los sellos de metadatos de ambas cámaras
llegaron con cadencia regular. Los metadatos sirven como referencia de
cadencia, sin medir directamente la entrega de todas las imágenes al
tracker. La evidencia apunta al intervalo y la latencia del flujo de
seguimiento, con detecciones válidas que envejecen entre actualizaciones.
Esta captura no permite repartir la demora entre la entrega de la
imagen, la selección de fotogramas y el procesamiento del AprilTag.

B con movimiento queda pendiente. Siguiente comprobación con el
robot inmovilizado: medir los tiempos de recepción de imagen, inicio y
fin del detector y publicación del tracker en el mismo reloj. Mantener
el vencimiento de 250 ms mientras se identifica dónde se acumula el
retraso.

Muestras crudas locales:
`pruebas_robot/corridas/20261130T152800897177597Z_B_real/diagnostico_previo.json`.
