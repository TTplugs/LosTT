# LosTT · R1 para S2400

Coloración de cinta con interpolación entre doce perfiles y control de la separación estéreo de las fluctuaciones.

[Compilación e instalación](../README.md) · [Mediciones R1](LosTT-resultados.txt)

## Qué probar

1. Usa una señal mono en ambos canales. Pon Noise, Fail, Dry, Wow y Flut a cero. Recorre Model de 0 a 11, incluidas las posiciones intermedias. Sube Sat por pasos y compara a volumen igualado. Digital conserva una parte de la señal sin cuantizar.
2. Prueba el perfil 7 con una nota sostenida. Pon AuxMod en 0, Onset en 0,20 y Dry en 0. Mantén AuxOn más de medio segundo y suéltalo. Debes oír una caída de afinación hasta el silencio y una vuelta breve a la señal actual. Con Dry activado se mantiene la vía seca. La frenada dura entre 12 y 1612 ms según Onset. El fundido de vuelta dura 12 ms.
3. En el perfil 6 sube Wow, Flut y Fail. Compara Spread a cero y al máximo en estéreo y al sumar a mono. Con Noise apagado y Spread a cero las dos salidas deben coincidir para la misma entrada mono. Prueba DropBy y SnagBy por separado.
4. Escucha Dry a 1 y 2 con ambas posiciones de DryTyp. El camino seco lleva la misma demora nominal que el procesado, unas 7,1 ms (341 muestras a 48 kHz y 314 a 44,1 kHz). Tenlo en cuenta si mezclas en paralelo con una pista externa. La modulación aporta variación adicional.

## Panel

| Página | A | B | C | D |
|---|---|---|---|---|
| 1 | Model | Wow | Flut | Sat |
| 2 | Fail | Vol | Dry | Noise |
| 3 | AuxMod | AuxOn | Onset | Spread |
| 4 | DryTyp | DropBy | SnagBy | HumBy |
| 5 | Hiss | Mech | MechTy | Pop |
| 6 | InMode | — | — | — |

## Diseño y comprobaciones

Se mantienen los perfiles de [LosTT original](https://github.com/TTplugs/LosTT/tree/63067e37005fe8125482e927d78ffb4d30e0703d). Frecuencias y ganancias positivas interpoladas en escala logarítmica, saturación tras la lectura, compresión enlazada y filtros independientes para DryTyp. Wow y Flut comparten transporte. Spread actúa con Fail. Los eventos aleatorios usan un reloj de referencia de 48 kHz independiente del ruido. El búfer estéreo ocupa 648 952 bytes a 48 kHz. La reserva se realiza al crear la instancia.

Dos compilaciones idénticas para Linux ARM64. Pruebas en QEMU a 44,1 y 48 kHz. Se comprobaron los 21 mandos, la salida finita, la señal mono y los 23 puntos de Model. El procesado en el mismo búfer coincidió con el separado a 48 kHz. Con tono de 1 kHz y ventanas de 40 ms se midieron 40, 38, 21, 4 y 40 cruces ascendentes antes, durante y después de Stop. El pico en la parada sostenida fue cero. En la copia instrumentada, 165 eventos por frecuencia en el recorrido de dos segundos con la misma semilla y cero lecturas limitadas. Se comprobó el fallo de las dos reservas y la recuperación.

En [el registro de medidas](LosTT-resultados.txt), PROFILE indica frecuencia de muestreo, Model, ganancias RMS en dB a 100 Hz, 1 kHz y 8 kHz con amplitud 0,005 y relación porcentual entre residuo y fundamental a 1 kHz con amplitud 0,6. Incluye los efectos de la reducción digital. Los contadores EVENT y MEMTEST proceden de pruebas instrumentadas aparte.

Los perfiles son aproximaciones creativas. Falta calibrar con capturas del pedal y comprobar la carga de CPU, el sonido y el panel en la S2400 física.
