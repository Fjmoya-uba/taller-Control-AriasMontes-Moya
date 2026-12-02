# Comparación de retardos del observador

Abrir `comparar_retardos_observador.ino` en Arduino IDE. Usa el servo y la IMU, los coeficientes del observador angular Tustin
y la secuencia de excitación de la práctica 7. Hacer la prueba
con el carro retirado. Requiere Servo, Adafruit MPU6050, Adafruit Unified Sensor
y Adafruit BusIO. Mantener la barra horizontal e inmóvil durante los dos segundos de
calibración. La secuencia 1544, 1800, 1544 y 1300 µs se repite, con dos
segundos por nivel. Para finalizar, cortar la alimentación del montaje.
El LED se enciende si el ensayo se detiene por un fallo.

Los dos observadores corren en paralelo con el mismo ángulo y las mismas ganancias. El único cambio es el par de comandos
del término trapezoidal: uno usa u[k-1] y u[k-2] y el otro usa u[k-2] y
u[k-3]. El giroscopio corregido por sesgo se registra como referencia de
velocidad angular. El servo recibe la secuencia de prueba directamente.

## Simulink

Usar `arduino_serial_comentado_2021_slx_8_entradas.slx` como receptor y
seleccionar el puerto COM de la placa. Serial Receive recibe 8 valores
`single` little endian, encabezado ASCII `abcd` ([97 98 99 100]), a
115200 baud. La trama tiene 36 bytes y se envía cada 20 ms.

| Canal | Señal | Unidad |
|---|---|---|
| 1 | Ángulo medido (filtro complementario) | rad |
| 2 | Velocidad angular del giroscopio | rad/s |
| 3 | Ángulo estimado con una muestra | rad |
| 4 | Velocidad angular estimada con una muestra | rad/s |
| 5 | Ángulo estimado con dos muestras | rad |
| 6 | Velocidad angular estimada con dos muestras | rad/s |
| 7 | Comando al servo respecto del centro | µs |
| 8 | Fallo (máscara de bits) | — |

El modelo de Simulink tiene rótulos de su ensayo anterior. Usar las salidas
del Demux según esta tabla. Superponer 2, 4 y 6 para comparar velocidad, y
1, 3 y 5 para comparar ángulo. Mirar especialmente los transitorios tras
los cambios del canal 7. Si se calcula RMSE, usar las mismas ventanas de
transitorio y muestras válidas para los dos observadores.

El canal 8 vale cero durante un ensayo sin fallos. Bits: 1 lectura de IMU inválida, 2 plazo perdido, 4 trama omitida y 8 estimación no
finita. Una pérdida de plazo puede cortar la transmisión.
