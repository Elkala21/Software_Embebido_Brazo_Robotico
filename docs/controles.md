# Controles del brazo (RadioMaster T8L)

Cada stick mueve **un solo servo a la vez**. El switch de su lado decide cuál.

| Switch | Posición del switch | Stick | Movimiento del stick | Servo |
|---|---|---|---|---|
| **SB** | Arriba (LOW) | Izquierdo | Izquierda / derecha | Base |
| **SB** | Centro (MID) | Izquierdo | Izquierda / derecha | Rotación de muñeca |
| **SB** | Abajo (HIGH) | Izquierdo | Arriba = abrir / abajo = cerrar | Pinza |
| **SC** | Arriba (LOW) | Derecho | Arriba / abajo | Hombro |
| **SC** | Centro (MID) | Derecho | Arriba / abajo | Codo |
| **SC** | Abajo (HIGH) | Derecho | Arriba / abajo | Pitch de muñeca |

SA y SD no se usan por ahora.

## Cómo se mueve

- **Por velocidad:** mientras el stick está empujado, el servo avanza. Cuanto más lo empujas, más rápido avanza. Al soltar el stick, el servo se queda donde está.
- **Límites:** ningún servo pasa de sus límites físicos, aunque el stick siga empujado.
- **Armado:** después de cambiar un switch, el servo elegido no se mueve hasta que su stick pasa por el centro. Esto evita que salte si el stick ya estaba empujado.
- **Acelerador (eje Y del stick izquierdo):** no regresa solo al centro. Para que la pinza se detenga, hay que llevarlo al centro con la mano.
- **Sin enlace:** si el control se apaga o pierde señal, todos los servos se quedan quietos.

## Pendiente de verificar en el brazo

- Que "arriba" en SB y SC corresponda a LOW. Es lo normal en EdgeTX, pero depende de la configuración del modelo.
- Que cada servo gire hacia el lado indicado. Si alguno gira al revés, se corrige en la configuración de esa articulación en `main/control_task.c`, no en el radio.
