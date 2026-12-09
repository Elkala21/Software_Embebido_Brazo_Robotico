# Controles del brazo (RadioMaster T8L)

## Seguro: SE

El brazo **solo responde con SE liberado** (CH5 en su valor mínimo).
Con SE presionado, ninguna articulación se mueve: ni con los sticks, ni con los switches, ni con la rueda.

## Sticks: SB elige qué mueve el stick izquierdo, SC qué mueve el derecho

| Posición del switch | Stick izquierdo (SB) | Stick derecho (SC) |
|---|---|---|
| 1ª: arriba (LOW) | Izquierda/derecha = **base**, arriba/abajo = **hombro** | Izquierda/derecha = **rotación de muñeca**, arriba/abajo = **codo** |
| 2ª: centro (MID) | Solo arriba/abajo = **hombro** | Solo arriba/abajo = **codo** |
| 3ª: abajo (HIGH) | Solo izquierda/derecha = **base** | Solo izquierda/derecha = **rotación de muñeca** |

Las posiciones 2ª y 3ª dejan un solo eje activo, para mover una articulación sin mover la otra por accidente.

## Pitch de la muñeca: SA y SD

| SA | SD | Pitch |
|---|---|---|
| Activo | Inactivo | Sube |
| Inactivo | Activo | Baja |
| Los dos o ninguno | | Se queda quieto |

"Activo" es la posición HIGH del switch, la que envía el valor máximo del canal.

## Pinza: rueda S1 (CH10)

La **posición de la rueda es la posición de la pinza**: en un extremo, cerrada; en el otro, abierta.
Si la rueda se gira rápido, la pinza la sigue a su velocidad máxima, sin saltos.

## Cómo se mueven los sticks y switches

- **Por velocidad:** mientras el stick o el switch está activo, la articulación avanza. Con los sticks, cuanto más los empujas, más rápido avanza. Al soltar, se queda donde está.
- **Límites:** ninguna articulación pasa de sus límites físicos.
- **Armado:** después de cambiar un switch, liberar SE o recuperar la señal, una articulación no se mueve hasta que su stick pasa por el centro, o hasta que SA y SD quedan en reposo. Esto evita saltos.
- **Sin enlace:** si el control se apaga o pierde señal, todo se queda quieto.

## Pendiente de verificar en el brazo

- Que "arriba" en SB y SC corresponda a LOW, y que la posición activa de SA y SD sea la esperada.
- Que S1 esté asignada a CH10 en los mixers del modelo en EdgeTX.
- El sentido de giro de cada articulación. Si alguna gira al revés, se corrige en `main/control_task.c`.
