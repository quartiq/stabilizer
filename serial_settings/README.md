# Persistent Settings Management Serial Interface

## Description
This crate provides a simple means to load, configure, and store device settings over a serial
(i.e. text-based) interface. It is ideal to be used with serial ports and terminal emulators,
and exposes a simple way to allow users to configure device operation.

## Example
Let's assume that your settings structure looks as follows:
```rust
#[derive(miniconf::Tree, ...)]
struct Settings {
    broker: String,
    id: String,
}
```

A user would be displayed the following terminal interface:
```
 help
AVAILABLE ITEMS:
  get [path]
  set <path> <value>
  store [path]
  clear [path]
  platform <cmd>
  help [ <command> ]

> get
Available settings:
/broker: "test" [default: "mqtt"] [not stored]
/id: "04-91-62-d2-a8-6f" [default] [not stored]
```

## Design
Settings are specified in a [`miniconf`] settings tree and are transferred over the
serial interface using JSON encoding. This means that things like strings must be encased in
quotes.

## Limitations
Currently, there is a hardcoded limit of 128-bytes on the settings path. This is arbitrary and
can be changed if needed.

## Resumable readout
`Runner::new` retains the original interface requirements and synchronous behavior.
`Runner::new_nonblocking` opts into resumable `get` using an interface implementing
`TryWrite`. Call `poll` periodically even if there are no new USB events. The USB
transmit queue need not hold a complete response. One record is staged in 2 KiB;
larger records report an error and the next setting is still processed. Both
constructors accept caller-sized input buffers. Echoes larger than the staging
area, other commands, and persistent-storage operations retain their synchronous
behavior. The per-poll limits bound steps and resumable output, not elapsed time.

After 500 consecutive polls without output progress, the runner cancels the
readout and permits queued commands to run. Configure this limit with
`set_stall_limit`; its duration depends on the caller's polling cadence.
`cancel_output` cancels explicitly. Cancellation notices are retried but do not
block command processing. `take_cancellation` reports the most recent reason.

USB callers should supply configured/DTR state with `observe_session` after USB
polling. Deconfiguration, suspend, or a DTR falling edge cancels unsent output,
silently erases partial input, and discards buffered RX until idle. A client that
never asserts DTR remains supported. Hosts should wait for the prompt before
sending new commands. A physical USB reset clears the USB driver's queues;
DTR close cannot recall bytes already accepted by that driver, so the host must
drain them. Other transports can call `reset_session` directly.
