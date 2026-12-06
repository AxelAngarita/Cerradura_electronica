Cómo correrlo

1. Descargar. Clona el repositorio con git clone https://github.com/AxelAngarita/Cerradura_electronica.git, o usa Code → Download ZIP.

2. Proyecto en Quartus. En File → New Project Wizard elige el dispositivo EP4CE6E22C8. Agrega solo los 9 archivos .v: cerradura_top, lock_ctrl, keypad4x4, lcd1602, rc522_reader, servo_ctrl, buzzer_ctrl, door_sensor y bt_uart. Los dos .bak no se usan.

3. Nivel superior. En Assignments → Settings → General, escribe cerradura_top en Top-level entity, sin .v.

4. Pines. Importa pines_plantilla.qsf (Assignments → Import Assignments).
