# Arquitectura del firmware

Este documento explica cómo se organiza el código y qué archivo depende de cuál.

## Capas

El proyecto sigue el orden de capas habitual de ESP-IDF. Cada capa usa solo las de abajo, nunca las de arriba:

| Capa | Dónde | Qué contiene |
|---|---|---|
| Aplicación | `main/` | `app_main`: inicializa todo y arranca las tareas |
| Tareas | `components/*_task/` | Una tarea de FreeRTOS por componente |
| Lógica | `crsf`, `rc_input`, `joint`, `sequence`, `switch_gesture`, `sequence_store` | C puro, sin hardware, por lo que se puede probar en la PC. `sequence_store` es la excepción: usa NVS. |
| BSP | `components/bsp/` | Todo lo específico de la placa: pines, PWM de servos, UART del receptor y pantalla OLED |
| ESP-IDF | Framework y `managed_components/u8g2` | Drivers del ESP32, FreeRTOS, NVS y la librería de la pantalla |

## Dependencias entre componentes

Cada flecha significa "usa a". Los tipos de flecha corresponden a lo que declara cada `CMakeLists.txt`:

- **Línea continua (`REQUIRES`):** el header público del componente expone tipos del otro. Quien incluya ese header también recibe la dependencia.
- **Línea punteada (`PRIV_REQUIRES`):** solo el `.c` la usa; queda oculta para los demás.

```mermaid
flowchart TD
    subgraph APP["Aplicación"]
        main["main"]
    end

    subgraph TASKS["Tareas (FreeRTOS)"]
        radio_task["radio_task"]
        control_task["control_task"]
        storage_task["storage_task"]
        monitor_task["monitor_task"]
        display_task["display_task"]
    end

    subgraph LOGIC["Lógica"]
        rc_input["rc_input"]
        crsf["crsf"]
        joint["joint"]
        sequence["sequence"]
        sequence_store["sequence_store"]
        switch_gesture["switch_gesture"]
    end

    subgraph BOARD["BSP"]
        bsp["bsp"]
    end

    subgraph IDF["ESP-IDF"]
        drivers["esp_driver_gpio / ledc / uart / i2c"]
        u8g2["u8g2"]
        nvs_flash["nvs_flash"]
    end

    main -.-> bsp
    main -.-> rc_input
    main -.-> radio_task
    main -.-> storage_task
    main -.-> control_task
    main -.-> monitor_task
    main -.-> display_task
    main -.-> nvs_flash

    radio_task -.-> bsp
    radio_task -.-> crsf
    radio_task -.-> rc_input

    control_task --> bsp
    control_task -.-> radio_task
    control_task -.-> storage_task
    control_task -.-> joint
    control_task -.-> rc_input
    control_task -.-> sequence
    control_task -.-> sequence_store
    control_task -.-> switch_gesture

    storage_task --> sequence
    storage_task -.-> sequence_store

    monitor_task -.-> control_task
    monitor_task -.-> bsp
    display_task -.-> control_task
    display_task -.-> bsp

    rc_input --> crsf
    sequence_store --> sequence
    sequence_store -.-> nvs_flash

    bsp -.-> drivers
    bsp -.-> u8g2
```

Las cuatro dependencias públicas (`REQUIRES`) tienen un motivo concreto:

| Componente | Requiere | Porque su header público usa |
|---|---|---|
| `control_task` | `bsp` | `SERVO_COUNT` de `servo.h`, para el tamaño del arreglo de estados |
| `storage_task` | `sequence` | `sequence_t` en `storage_task_request_save` |
| `sequence_store` | `sequence` | `sequence_t` en `load` y `save` |
| `rc_input` | `crsf` | `crsf_channels_t` en `rc_input_decode` |

No hay ciclos: ningún componente de abajo conoce a los de arriba. Por ejemplo, `radio_task` no sabe que existe `control_task`. Solo publica datos, y quien los necesite los lee.

## Archivos de cada componente

Cada componente tiene la misma forma: `include/` guarda el header público y `src/` guarda la implementación. Cada `.c` incluye primero su propio header.

| Componente | Header público | Implementación | Otros |
|---|---|---|---|
| `bsp` | `bsp.h`, `servo.h`, `receiver.h`, `display.h` | `bsp.c`, `servo.c`, `receiver.c`, `display.c` | `src/bsp_config.h` (privado: pines y frecuencias) |
| `crsf` | `crsf.h` | `crsf.c` | |
| `rc_input` | `rc_input.h` | `rc_input.c` | |
| `joint` | `joint.h` | `joint.c` | |
| `sequence` | `sequence.h` | `sequence.c` | |
| `sequence_store` | `sequence_store.h` | `sequence_store.c` | |
| `switch_gesture` | `switch_gesture.h` | `switch_gesture.c` | |
| `radio_task` | `radio_task.h` | `radio_task.c` | |
| `storage_task` | `storage_task.h` | `storage_task.c` | |
| `control_task` | `control_task.h` | `control_task.c` | `Kconfig.projbuild` (modo de caracterización) |
| `monitor_task` | `monitor_task.h` | `monitor_task.c` | |
| `display_task` | `display_task.h` | `display_task.c` | |
| `main` | — | `main.c` | |

### Dentro del BSP

`bsp.h` es la única entrada para inicializar la placa. `bsp_config.h` es privado (`PRIV_INCLUDE_DIRS "src"`), así que ningún otro componente conoce los pines.

```mermaid
flowchart TD
    bsp_c["bsp.c"] --> servo_h["servo.h"]
    bsp_c --> receiver_h["receiver.h"]
    bsp_c --> display_h["display.h"]

    servo_c["servo.c"] --> servo_h
    receiver_c["receiver.c"] --> receiver_h
    display_c["display.c"] --> display_h

    servo_c --> config["bsp_config.h (privado)"]
    receiver_c --> config
    display_c --> config

    servo_c --> ledc["driver/ledc + gpio"]
    receiver_c --> uart["driver/uart"]
    display_c --> i2c["driver/i2c_master"]
    display_c --> u8g2["u8g2"]
```

## Comunicación entre tareas en ejecución

El diagrama anterior muestra quién incluye a quién al compilar. Este muestra cómo viajan los datos cuando el programa corre. `main` crea la cola y el grupo de eventos y se los pasa a las tareas al arrancarlas.

```mermaid
flowchart LR
    rx(["Receptor XR2<br/>UART2, CRSF"]) --> radio_task

    radio_task["radio_task<br/>prioridad 5"] -- "xQueueOverwrite<br/>rc_input_t" --> queue[["Cola de 1 elemento"]]
    radio_task -- "RADIO_TASK_EVENT_LINK_OK" --> events[["Grupo de eventos"]]

    queue -- "xQueuePeek" --> control_task["control_task<br/>prioridad 4, cada 20 ms"]
    events -- "xEventGroupGetBits" --> control_task

    control_task -- "PWM" --> servos(["6 servos"])
    control_task -- "storage_task_request_save<br/>copia + notificación" --> storage_task["storage_task<br/>prioridad 2"]
    storage_task --> nvs(["Flash NVS"])

    control_task -- "estados y status<br/>protegidos con mutex" --> shared[["control_task_get_states<br/>control_task_get_status"]]
    shared --> monitor_task["monitor_task<br/>prioridad 1, cada 200 ms"]
    shared --> display_task["display_task<br/>prioridad 1, cada 200 ms"]

    monitor_task --> serial(["Monitor serie"])
    display_task --> oled(["OLED SSD1306"])
```

| Mecanismo | Entre | Por qué ese mecanismo |
|---|---|---|
| Cola de longitud 1 con `xQueueOverwrite` / `xQueuePeek` | `radio_task` → `control_task` | Solo importa la lectura más reciente del control. Sobrescribir evita que se acumulen lecturas viejas. |
| Grupo de eventos, bit `RADIO_TASK_EVENT_LINK_OK` | `radio_task` → `control_task` | Un estado de sí o no que cualquier tarea puede consultar sin consumirlo |
| Notificación de tarea + mutex | `control_task` → `storage_task` | Escribir en flash es lento. La tarea de control solo copia la secuencia y sigue; varias peticiones seguidas se juntan en una sola escritura. |
| Mutex con funciones `get` | `control_task` → `monitor_task`, `display_task` | Leen una copia consistente de los ángulos y del modo sin frenar el lazo de control |
