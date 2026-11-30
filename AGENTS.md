# Trabajo en el robot del parcial

- Lee `docs/exam_rules.md` y contrasta los criterios de evaluación con la aclaración del profesor. Para ensayos físicos usa `docs/robot_test_plan.md`.
- Ejecuta `cd software/src && python -m pytest` para verificar la lógica. Percepción, esquinas y navegación se prueban sin ROS y se comparten con `simulation/`.
- Conserva el mando `cmd_vel → freno_lidar → cmd_vel_safe → driver`. Usa `dry_run:=true` para verificar el nodo ROS con las ruedas quietas. El equipo del robot opera los ensayos con movimiento.
- Los cambios de calibración van en el YAML y se respaldan con la medición del ensayo. Antes de desplegar revisa el diff de calibración y qué versión corre en la Pi.
- La visualización consume datos del robot. La marcha, la parada y las transiciones de fase deben poder probarse con la visualización apagada.
