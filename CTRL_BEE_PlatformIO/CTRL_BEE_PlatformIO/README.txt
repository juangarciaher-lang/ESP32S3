Proyecto convertido a PlatformIO.

Estructura:
- platformio.ini
- src/main.cpp

Pasos en VS Code:
1) Instala la extensión PlatformIO IDE.
2) Abre esta carpeta completa.
3) Conecta el ESP32-S3 por USB.
4) Build = compilar.
5) Upload = grabar en la placa.
6) Monitor = puerto serie a 115200.

Notas:
- El código original se ha copiado íntegro como src/main.cpp.
- La placa se ha configurado como esp32-s3-devkitc-1, que suele corresponder a “ESP32S3 Dev Module”.
- Si tu placa concreta usa otra variante, se puede ajustar el parámetro `board`.
- PlatformIO descargará automáticamente plataforma, toolchain y librerías al primer build.
