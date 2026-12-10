# Controles del brazo (RadioMaster T8L)

El switch **SE** elige el modo:

| SE | Modo | Para qué |
|---|---|---|
| Liberado (CH5 al mínimo) | **Manual** | Mover el brazo con los sticks, los switches y la rueda |
| Presionado y bloqueado (CH5 al máximo) | **Programación** | Grabar, guardar y ejecutar rutinas de poses |

---

## Modo manual (SE liberado)

### Sticks: SB elige qué mueve el stick izquierdo, SC qué mueve el derecho

| Posición del switch | Stick izquierdo (SB) | Stick derecho (SC) |
|---|---|---|
| 1ª: arriba (LOW) | Izquierda/derecha = **base**, arriba/abajo = **hombro** | Izquierda/derecha = **rotación de muñeca**, arriba/abajo = **codo** |
| 2ª: centro (MID) | Solo arriba/abajo = **hombro** | Solo arriba/abajo = **codo** |
| 3ª: abajo (HIGH) | Solo izquierda/derecha = **base** | Solo izquierda/derecha = **rotación de muñeca** |

Las posiciones 2ª y 3ª dejan un solo eje activo, para mover una articulación sin mover la otra por accidente.

### Pinza: SA y SD

| SA | SD | Pinza |
|---|---|---|
| Presionado | Suelto | Aumenta su ángulo |
| Suelto | Presionado | Disminuye su ángulo |
| Los dos o ninguno | | Se queda quieta |

### Pitch de la muñeca: rueda S1 (CH10)

La **posición de la rueda es la posición del pitch**: cada extremo de la rueda corresponde a un límite del pitch.
Si la rueda se gira rápido, la muñeca la sigue a su velocidad máxima, sin saltos.

### Cómo se mueve

- **Por velocidad:** mientras el stick o el botón está activo, la articulación avanza. Con los sticks, cuanto más los empujas, más rápido avanza. Al soltar, se queda donde está.
- **Ejes independientes:** al empujar un stick hacia un eje, la desviación involuntaria del otro eje se ignora. Para mover los dos servos a la vez, empuja en diagonal a propósito; los dos se mueven, un poco más lento.
- **Límites:** ninguna articulación pasa de sus límites físicos.
- **Armado:** después de cambiar un switch, volver del modo programación o recuperar la señal, una articulación no se mueve hasta que su stick pasa por el centro, o hasta que SA y SD quedan sueltos. Esto evita saltos.

---

## Modo programación (SE bloqueado)

En este modo los sticks y SA/SD **no mueven el brazo**: sirven para editar y ejecutar rutinas.

### Las dos listas de pasos

Cada lista tiene **10 pasos** (del 0 al 9). Cada paso guarda la posición de los 6 servos.

| Lista | Dónde vive | Para qué |
|---|---|---|
| **Local** | RAM: se borra al apagar | Grabar y ejecutar la rutina |
| **NVS** | Flash: sobrevive a los reinicios | Guardar la rutina de forma permanente |

Borrar un paso **lo deja vacío**: los demás pasos conservan su número, y la rutina se salta los vacíos.

### Elegir el paso [i]

| Stick | Movimiento | Efecto |
|---|---|---|
| Izquierdo | Golpe a la derecha / izquierda | Paso local siguiente / anterior |
| Derecho | Golpe a la derecha / izquierda | Paso NVS siguiente / anterior |

Cada golpe mueve **un** paso. Para el siguiente golpe, el stick tiene que regresar al centro.

### Botones SA y SD

| Gesto | Acción |
|---|---|
| **Doble clic en SA** | Guarda la pose actual del brazo en `local[i]` |
| **Doble clic en SD** | Borra `local[i]` |
| **Mantener SA 2 s** | Copia `local[i]` en `NVS[i]` (i = paso elegido con el stick derecho) |
| **Mantener SD 2 s** | Borra `NVS[i]` |
| **Clic en SA + SD a la vez** | Ejecuta la rutina local una vez |
| **Doble clic en SA + SD a la vez** | Ejecuta la rutina local **en ciclo**, de ida y vuelta sin parar |
| **Mantener SA + SD 5 s** | Reemplaza **toda** la lista local con la de la NVS |

- **Clic:** presionar y soltar en menos de 0.5 s.
- **Doble clic:** el segundo clic empieza a menos de 0.4 s de haber soltado el primero.
- Un clic simple, de un botón o de los dos, se ejecuta **0.4 s después de soltar**: es el tiempo que se espera para saber si es un doble clic.
- Una pulsación de entre 0.5 s y 2 s no hace nada.
- Al entrar al modo, SA y SD se ignoran hasta que estén **sueltos los dos**.

### Ejecutar la rutina

- Las ejecuciones van **de ida y vuelta**: la primera recorre los pasos del primero al último, la siguiente del último al primero, y así sucesivamente.
- Todas las articulaciones se mueven a la vez y **llegan juntas** a cada paso.
- **Una ejecución simple termina sola**: mientras corre, se ignoran los sticks, los botones y SE.
- **Una ejecución en ciclo** va de ida y vuelta indefinidamente. Se detiene en el acto, y el brazo se queda donde está, con:
  - otro **doble clic en SA + SD**, o
  - **liberar SE** (pasa a modo manual).
- **Si se pierde la señal**, cualquier rutina se detiene. El siguiente clic en SA+SD la continúa desde el último paso al que llegó, en el mismo sentido.

### Ejemplo: grabar y guardar una rutina de 3 poses

1. En modo manual, lleva el brazo a la primera pose. Bloquea SE.
2. Con el stick izquierdo, elige `local[0]`. Haz doble clic en SA.
3. Libera SE, lleva el brazo a la segunda pose, bloquea SE, elige `local[1]` y haz doble clic en SA.
4. Repite para la tercera pose en `local[2]`.
5. Haz clic en SA+SD para probar la rutina; otro clic la regresa al inicio.
6. Para guardarla: con el stick derecho elige `NVS[0]` y mantén SA 2 s. Repite con `NVS[1]` y `NVS[2]`.
7. Después de un reinicio: bloquea SE, mantén SA+SD 5 s para recuperarla y haz clic en SA+SD para ejecutarla.

---

## En cualquier modo

- **Sin enlace:** si el control se apaga o pierde señal, todo se queda quieto.
- El monitor serie muestra el ángulo de cada servo y cada acción del modo programación (paso elegido, guardado, borrado, inicio y fin de la rutina).

## Pendiente de verificar en el brazo

- Que "arriba" en SB y SC corresponda a LOW, y que SA y SD presionados envíen HIGH.
- Que S1 esté asignada a CH10 en los mixers del modelo en EdgeTX, con **Switch Mode = Wide** en ExpressLRS para que la rueda tenga resolución fina.
- El sentido de giro de cada articulación. Si alguna gira al revés, se corrige en `components/control_task/src/control_task.c`.
