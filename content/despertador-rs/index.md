+++
title = "despertador-rs: un reloj despertador con Rust y Embassy"
date = 2026-12-01
description = "Un despertador hecho con una Raspberry Pi Pico, un OLED, un teclado matricial y un buzzer, escrito en Rust no_std con tareas async de Embassy. Recorrido por el código."
[taxonomies]
categories = ["article"]
tags = ["Rust", "Embebidos"]
+++

[despertador-rs](https://github.com/elsuizo/despertador-rs) es un reloj
despertador hecho desde cero: una Raspberry Pi Pico, una pantallita OLED, un
teclado de membrana y un buzzer. Todo el firmware está escrito en Rust
`no_std` usando [Embassy](https://embassy.dev), un framework que permite
escribir firmware con `async`/`await` en lugar de pelearse a mano con
interrupciones y máquinas de estado del scheduler.

En este post hago un recorrido por el código: cómo está organizado en tareas,
cómo se comunican entre ellas y cómo la lógica del reloj quedó como una máquina
de estados que se escribe casi sola gracias al pattern matching de Rust.

![El despertador mostrando la hora en el OLED](./montaje-hora.jpg)

## El hardware

| Componente | Conexión |
| --- | --- |
| Raspberry Pi Pico (RP2040, Cortex-M0+) | el cerebro, usa el **RTC interno** del chip |
| OLED SH1106 de 128×64 | I2C1: `SDA` en GP14, `SCL` en GP15 |
| Teclado matricial 4×4 | filas en GP0–GP3 (entradas con pull-up), columnas en GP4–GP7 |
| Buzzer | GP8 |
| LED de la placa | GP25, se prende al terminar la inicialización |

Para grabar y depurar se usa [probe-rs](https://probe.rs) (en
`.cargo/config.toml` el runner es `probe-rs run --chip RP2040`) y los logs
salen por RTT con `defmt`, así que un `cargo run` compila, flashea y muestra
los mensajes en la terminal.

## Arquitectura: cuatro tareas y unos canales

El `main` inicializa los periféricos y lanza cuatro tareas que corren
concurrentemente sobre el executor de Embassy. Ninguna llama a otra
directamente: se hablan mediante canales.

```text
 ┌──────────────┐  Msg (teclas)
 │  keypad2msg  │──────────────────┐
 └──────────────┘  EVENTS_CHANNEL  │
                                   ▼
 ┌──────────────────┐ AlarmEvent ┌────────────────────┐
 │ clock_controller │───────────▶│  clock_state_task  │
 │      (RTC)       │◀───────────│     (ClockFSM)     │
 └──────────────────┘ nueva hora └────────────────────┘
          │           o alarma             │
          │ DateTime                       │ ClockState
          │ TIME_STATE_CHANNEL             ▼
          │                     ┌─────────────────────┐
          └────────────────────▶│ show_display_states │
                                │   (OLED + buzzer)   │
                                └─────────────────────┘
```

- **`keypad2msg`** escanea el teclado cada 10 ms y publica qué tecla se
  apretó.
- **`clock_state_task`** es el cerebro: recibe teclas y la hora actual, y
  avanza la máquina de estados.
- **`show_display_states`** dibuja en el OLED lo que corresponde a cada estado
  y hace sonar el buzzer.
- **`clock_controller`** es el único dueño del RTC: publica la hora, aplica
  los cambios de hora o alarma que vienen de la interfaz y avisa cuando suena
  la alarma.

Los canales son `PubSubChannel` de `embassy-sync`: varios publicadores, varios
suscriptores y capacidad fija en tiempo de compilación (nada de heap). Para no
repetir esos tipos genéricos larguísimos, el código define unos alias:

```rust
type ChannelMutex = CriticalSectionRawMutex;

// Short-hand type alias for PubSubChannel
type Pub<T, const N: usize> = Publisher<'static, ChannelMutex, T, 1, N, 2>;
type Sub<T, const N: usize> = Subscriber<'static, ChannelMutex, T, 1, N, 2>;
type Ch<T, const N: usize> = PubSubChannel<ChannelMutex, T, 1, N, 2>;

const EVENTS_CHANNEL_CAP: usize = 2;
pub type EventsMessageType = Msg;
pub type EventsMessagePub = Pub<EventsMessageType, EVENTS_CHANNEL_CAP>;
pub type EventsMessageSub = Sub<EventsMessageType, EVENTS_CHANNEL_CAP>;
pub static EVENTS_CHANNEL: Ch<EventsMessageType, EVENTS_CHANNEL_CAP> = PubSubChannel::new();
```

Los canales son `static`, así que cualquier tarea puede pedir su publicador o
suscriptor. El `main` los reparte al lanzar las tareas:

```rust
spawner.must_spawn(clock_controller(
    clock,
    TIME_STATE_CHANNEL.publisher().unwrap(),
    EVENTS_CHANNEL.publisher().unwrap(),
));
spawner.must_spawn(show_display_states(
    i2c,
    CLOCK_STATE_CHANNEL.subscriber().unwrap(),
    TIME_STATE_CHANNEL.subscriber().unwrap(),
    buzzer,
));
spawner.must_spawn(keypad2msg(keypad, EVENTS_CHANNEL.publisher().unwrap()));
spawner.must_spawn(clock_state_task(
    EVENTS_CHANNEL.subscriber().unwrap(),
    CLOCK_STATE_CHANNEL.publisher().unwrap(),
    fsm,
    TIME_STATE_CHANNEL.subscriber().unwrap(),
));
```

## Del teclado a los mensajes

Cada tecla física se convierte en una variante del enum `Msg`, con dos extras
que no son teclas: `Continue` ("no pasó nada, seguí en el mismo estado") y
`AlarmEvent` (lo publica el RTC cuando se dispara la alarma).

```rust
#[derive(Copy, Clone, Debug, Format)]
pub enum Msg {
    A, B, C, D,
    One, Two, Three, Four, Five, Six, Seven, Eight, Nine,
    Asterisk, Zero, Numeral,
    Continue,   // Continue in the actual state
    AlarmEvent, // alarm event signal
}
```

La tarea del teclado recorre la matriz y traduce cada `(fila, columna)` a un
mensaje. Al final de cada barrido publica `Continue`, y eso funciona como el
"tick" que hace avanzar a la máquina de estados aunque nadie toque nada:

```rust
#[embassy_executor::task]
pub async fn keypad2msg(keypad: Keypad, button_event: EventsMessagePub) {
    let mut ticker = Ticker::every(Duration::from_millis(10));
    let keys = keypad.decompose();

    loop {
        for (row_index, row) in keys.iter().enumerate() {
            for (col_index, key) in row.iter().enumerate() {
                if key.is_low().expect("Some problem with the keypad") {
                    match (row_index, col_index) {
                        (0, 0) => button_event.publish_immediate(Msg::One),
                        (0, 1) => button_event.publish_immediate(Msg::Two),
                        // ... una rama por cada tecla ...
                        (3, 3) => button_event.publish_immediate(Msg::D),
                        (_, _) => panic!("Nooo"),
                    }
                }
            }
        }
        button_event.publish(Msg::Continue).await; // no button was pressed
        ticker.next().await;
    }
}
```

El escaneo propiamente dicho (poner una columna en bajo y leer las filas) lo
hace el crate [`keypad`](https://crates.io/crates/keypad) con sus macros
`keypad_struct!` y `keypad_new!`.

## La máquina de estados

Toda la lógica del despertador vive en `clock.rs`. Los estados son un enum, y
algunos cargan datos: la fecha que se está editando o qué renglón del menú
está seleccionado.

```rust
#[derive(Debug, Clone)]
pub enum ClockState {
    DisplayTime(DateTime),
    SetTime(DateTime),
    SetAlarmTime(DateTimeFilter),
    DisplayAlarm,
    SetAlarm(bool),
    ShowImage,
    TestSound,
    StopAlarm,
    Alarm,
    Menu(bool, bool, bool), // menu rows
}
```

La transición es **un único `match` sobre el par `(estado, mensaje)`**. Esta
es mi parte favorita: la tabla de transiciones de la máquina de estados queda
escrita literalmente en el código, y el compilador nos obliga a cubrir todos
los casos.

```rust
pub async fn next_state(&mut self, msg: Msg) {
    use ClockState::*;
    use Msg::*;

    self.state = match (self.state.clone(), msg) {
        (StopAlarm, _) => DisplayTime(self.now.clone()),
        (DisplayTime(_), A) => DisplayAlarm,
        (DisplayTime(date), C) => SetTime(date),
        (DisplayTime(date), Continue) => DisplayTime(date),
        (DisplayTime(_), Numeral) => ShowImage,
        (DisplayTime(_), B) => Menu(false, false, false),
        (DisplayTime(_), AlarmEvent) => Alarm,
        // navegación del menú: A sube, D baja
        (Menu(true, false, false), D) => Menu(false, true, false),
        (Menu(false, true, false), D) => Menu(false, false, true),
        (Menu(false, false, true), D) => Menu(true, false, false),
        // ...
        (Alarm, Continue) => Alarm,
        (Alarm, Zero) => {
            info!("Alarm stopped");
            StopAlarm
        }
        (_, _) => DisplayTime(self.now.clone()),
    }
}
```

### Editando la hora con patrones `@`

En el modo `SetTime` cada tecla incrementa un campo de la fecha. Acá el código
usa un patrón muy lindo: `ref mut date @ DateTime { hour: h, .. }` hace dos
cosas a la vez. Desestructura el campo que nos interesa (`h`) y además nos da
una referencia mutable a toda la estructura (`date`) para modificarla:

```rust
// hour + 1
(SetTime(ref mut date @ DateTime { hour: h, .. }), A) => {
    date.hour = if h + 1 < 24 { h + 1 } else { 0 };
    SetTime(date.clone())
}
(SetTime(ref mut date @ DateTime { minute: m, .. }), B) => {
    date.minute = if m + 1 < 60 { m + 1 } else { 0 };
    SetTime(date.clone())
}
```

Cuando el usuario confirma con `0`, la nueva fecha viaja por un canal hacia la
tarea que controla el RTC, y volvemos a mostrar la hora:

```rust
(SetTime(date), Zero) => {
    TIME_CHANNEL.sender().send(date.clone()).await;
    DisplayTime(date.clone())
}
```

El modo `SetAlarmTime` es igual pero trabaja sobre un `DateTimeFilter`, el tipo
de `embassy-rp` para programar alarmas del RTC, donde cada campo es un
`Option` (`None` significa "cualquier valor").

En resumen, los controles quedan así:

| Estado | Tecla | Acción |
| --- | --- | --- |
| Hora | `B` | abre el menú |
| Hora | `C` | editar la hora directamente |
| Hora | `#` | muestra el logo de Rust |
| Menú | `A` / `D` | sube / baja |
| Menú | `*` | entra a la opción elegida |
| Edición | `1` `2` `#` | mes, día, año |
| Edición | `A` `B` `C` `D` | hora, minuto, segundo, día de la semana |
| Edición | `0` | confirma |
| Alarma sonando | `0` | la apaga |

## El dueño del RTC

`Clock` envuelve el `Rtc` de `embassy-rp` y guarda si hay una alarma programada:

```rust
pub struct Clock<'r, T: Instance> {
    pub rtc: Rtc<'r, T>,
    alarm: Option<DateTimeFilter>,
    periodic: bool,
}
```

La tarea `clock_controller` es un buen ejemplo de por qué `async` es tan
cómodo en embebidos. Con `select3` espera **a la vez** tres cosas distintas
(el tick del timer, la interrupción de alarma del RTC y una nueva hora que
llega desde la interfaz) y reacciona a la primera que ocurra:

```rust
match select3(ticker.next(), clock.wait_alarm(), receiver.receive()).await {
    // Timer expired
    Either3::First(_) => {
        let time = clock.read();
        time_signal_out.publish_immediate(time);
        // ... reprograma la alarma si es periódica ...
    }
    // Alarm triggered
    Either3::Second(_) => {
        info!("alarma!!!");
        events_input_out.publish_immediate(Msg::AlarmEvent);
    }
    // setting new time comming from ui
    Either3::Third(date) => {
        clock
            .rtc
            .set_datetime(date)
            .expect("Error setting the new datetime");
    }
}
```

Mientras ninguna de las tres cosas pase, la tarea no consume CPU: el executor
la despierta recién cuando alguna de esas futures está lista.

## Dibujando en el OLED

La tarea de display se suscribe a los cambios de estado y dibuja con
[`embedded-graphics`](https://crates.io/crates/embedded-graphics) sobre el
driver `sh1106`. Como no hay heap, los textos se arman con
`heapless::String` de capacidad fija y la macro `write!`:

```rust
ClockState::DisplayTime(_date) => {
    let time = time_signal_in.next_message_pure().await;
    let mut out: String<37> = String::new();
    write!(
        &mut out,
        "{:02}:{:02}:{:02}\n{:}-{:}-{:}\n{:?}",
        time.hour, time.minute, time.second,
        time.day, time.month, time.year,
        time.day_of_week
    )
    .unwrap();
    let _ = Text::new(&out, Point::new(30, 13), normal).draw(&mut display);
}
```

El menú resalta el renglón seleccionado invirtiendo los colores (texto apagado
sobre fondo encendido), y el logo de Rust es una imagen cruda de 64 píxeles de
ancho que se embebe en el binario con `include_bytes!`:

```rust
let logo_image = ImageRawLE::new(include_bytes!("../Images/rust.raw"), 64);
```

![El menú en el OLED (foto de 2024, cuando la tercera opción todavía era "Test sound")](./montaje-menu.jpg)

Cuando la alarma suena, la misma tarea hace sonar el buzzer con un patrón de
pitidos usando `Timer::after(...).await`, sin bloquear al resto del sistema.

## Lo que queda por hacer

La lista de TODOs al principio de `main.rs` deja claro hacia dónde va el
proyecto:

- un sonido de alarma más lindo usando **PWM** en lugar de prender y apagar el
  buzzer;
- reemplazar el crate `keypad` por un escaneo propio con arrays;
- sacar los `clone()` que aparecen por todos lados en la máquina de estados;
- y, según un comentario en `clock.rs`, una conexión por **UART** (con `serde`
  y `postcard` ya en las dependencias).

El código completo está en
[github.com/elsuizo/despertador-rs](https://github.com/elsuizo/despertador-rs).
