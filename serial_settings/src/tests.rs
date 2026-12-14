extern crate std;

use super::*;
use core::{convert::Infallible, num::NonZeroU16};
use std::{collections::VecDeque, string::String as StdString, vec::Vec};

#[derive(Clone, Copy, miniconf::Tree)]
struct Item {
    #[tree(with = miniconf::leaf)]
    value: u32,
}

#[derive(Clone, miniconf::Tree)]
struct TestSettings {
    #[tree(with = miniconf::leaf)]
    value: u32,
    items: [Item; 64],
}

impl Default for TestSettings {
    fn default() -> Self {
        Self {
            value: 0,
            items: [Item { value: 0 }; 64],
        }
    }
}

impl Settings for TestSettings {}

#[derive(Default)]
struct Port {
    input: VecDeque<u8>,
    output: Vec<u8>,
    held: bool,
    attempts: usize,
}

impl ErrorType for Port {
    type Error = Infallible;
}
impl ReadReady for Port {
    fn read_ready(&mut self) -> Result<bool, Infallible> {
        Ok(!self.input.is_empty())
    }
}
impl Read for Port {
    fn read(&mut self, buf: &mut [u8]) -> Result<usize, Infallible> {
        let count = buf.len().min(self.input.len());
        for byte in &mut buf[..count] {
            *byte = self.input.pop_front().unwrap();
        }
        Ok(count)
    }
}
impl Write for Port {
    fn write(&mut self, buf: &[u8]) -> Result<usize, Infallible> {
        // Model the original best-effort Write contract, independently of TryWrite.
        if !self.held {
            self.output.extend_from_slice(buf);
        }
        Ok(buf.len())
    }
    fn flush(&mut self) -> Result<(), Infallible> {
        Ok(())
    }
}
impl TryWrite for Port {
    fn try_write(&mut self, buf: &[u8]) -> Result<usize, Infallible> {
        self.attempts += 1;
        if self.held {
            return Ok(0);
        }
        // Short writes exercise the runner's retained offset.
        let n = buf.len().min(19);
        self.output.extend_from_slice(&buf[..n]);
        Ok(n)
    }
}

// Deliberately has no TryWrite or WriteReady implementation.
#[derive(Default)]
struct LegacyPort(Port);
impl ErrorType for LegacyPort {
    type Error = Infallible;
}
impl ReadReady for LegacyPort {
    fn read_ready(&mut self) -> Result<bool, Infallible> {
        self.0.read_ready()
    }
}
impl Read for LegacyPort {
    fn read(&mut self, buf: &mut [u8]) -> Result<usize, Infallible> {
        self.0.read(buf)
    }
}
impl Write for LegacyPort {
    fn write(&mut self, buf: &[u8]) -> Result<usize, Infallible> {
        self.0.write(buf)
    }
    fn flush(&mut self) -> Result<(), Infallible> {
        Ok(())
    }
}

#[derive(Default)]
struct TestPlatform<I> {
    port: I,
    commands: usize,
}
impl<I: Read + ReadReady + Write> Platform for TestPlatform<I> {
    type Interface = I;
    type Error = Infallible;
    type Settings = TestSettings;
    fn fetch<'a>(
        &mut self,
        _: &'a mut [u8],
        _: &[u8],
    ) -> Result<Option<&'a [u8]>, Infallible> {
        Ok(None)
    }
    fn store(
        &mut self,
        _: &mut [u8],
        _: &[u8],
        _: &[u8],
    ) -> Result<(), Infallible> {
        Ok(())
    }
    fn clear(&mut self, _: &mut [u8], _: &[u8]) -> Result<(), Infallible> {
        Ok(())
    }
    fn cmd(&mut self, _: &str) {
        self.commands += 1;
    }
    fn interface_mut(&mut self) -> &mut I {
        &mut self.port
    }
}

fn finish(
    runner: &mut Runner<TestPlatform<Port>>,
    settings: &mut TestSettings,
) -> usize {
    let mut updates = 0;
    for _ in 0..20000 {
        updates += usize::from(runner.poll(settings).unwrap());
        if runner.interface_mut().input.is_empty() && !runner.output_pending() {
            return updates;
        }
    }
    panic!("runner did not finish");
}

#[test]
fn original_constructor_accepts_old_interfaces_and_long_command_lines() {
    let mut settings = TestSettings::default();
    let mut line = [0; 512];
    let mut buffer = [0; 512];
    let mut runner = Runner::new(
        TestPlatform::<LegacyPort>::default(),
        &mut line,
        &mut buffer,
        &mut settings,
    )
    .unwrap();
    let port = &mut runner.interface_mut().0;
    port.input.extend(b"set ");
    port.input.extend(core::iter::repeat_n(b' ', 200));
    port.input.extend(b"/value 7\rget /value\r");
    assert!(runner.poll(&mut settings).unwrap());
    assert_eq!(settings.value, 7);
    assert!(
        StdString::from_utf8_lossy(&runner.interface_mut().0.output)
            .contains("/value: 7 [default] [not stored]\n")
    );
}

#[test]
fn opt_in_constructor_also_accepts_echoes_larger_than_staging() {
    let mut settings = TestSettings::default();
    let mut line = [0; 3072];
    let mut buffer = [0; 512];
    let mut runner = Runner::new_nonblocking(
        TestPlatform::<Port>::default(),
        &mut line,
        &mut buffer,
        &mut settings,
    )
    .unwrap();
    runner.interface_mut().input.extend(b"set ");
    runner
        .interface_mut()
        .input
        .extend(core::iter::repeat_n(b' ', 2300));
    runner
        .interface_mut()
        .input
        .extend(b"/value 9\rget /value\r");
    assert_eq!(finish(&mut runner, &mut settings), 1);
    assert_eq!(settings.value, 9);
    assert!(
        StdString::from_utf8_lossy(&runner.interface_mut().output)
            .ends_with("/value: 9 [default] [not stored]\n\n> ")
    );
}

#[test]
fn periodic_polling_finishes_without_further_input_events() {
    let mut settings = TestSettings::default();
    let mut line = [0; 128];
    let mut buffer = [0; 512];
    let mut runner = Runner::new_nonblocking(
        TestPlatform::<Port>::default(),
        &mut line,
        &mut buffer,
        &mut settings,
    )
    .unwrap();
    runner.interface_mut().output.clear();
    runner.interface_mut().input.extend(b"get\r");
    runner.poll(&mut settings).unwrap();
    assert!(runner.interface_mut().input.is_empty());
    assert!(runner.output_pending());
    // The transport has no further RX events. Firmware must still call poll.
    assert_eq!(finish(&mut runner, &mut settings), 0);
    let text = StdString::from_utf8_lossy(&runner.interface_mut().output);
    assert_eq!(text.lines().filter(|s| s.starts_with('/')).count(), 65);
    assert!(text.ends_with("/items/63/value: 0 [default] [not stored]\n\n> "));
}

#[test]
fn stalled_receiver_cancels_and_releases_queued_mutations_exactly_once() {
    let mut settings = TestSettings::default();
    let mut line = [0; 128];
    let mut buffer = [0; 512];
    let mut runner = Runner::new_nonblocking(
        TestPlatform::<Port>::default(),
        &mut line,
        &mut buffer,
        &mut settings,
    )
    .unwrap();
    runner.set_stall_limit(NonZeroU16::new(3).unwrap());
    runner
        .interface_mut()
        .input
        .extend(b"get\rset /value 7\rplatform reset\r");
    runner.poll(&mut settings).unwrap();
    runner.interface_mut().held = true;
    for _ in 0..2 {
        assert!(!runner.poll(&mut settings).unwrap());
        assert_eq!(runner.take_cancellation(), None);
    }
    assert!(!runner.poll(&mut settings).unwrap());
    assert_eq!(runner.take_cancellation(), Some(Cancellation::Stalled));
    let mut updates = 0;
    for _ in 0..10 {
        let attempts = runner.interface_mut().attempts;
        updates += usize::from(runner.poll(&mut settings).unwrap());
        assert!(runner.interface_mut().attempts - attempts <= 1);
    }
    assert_eq!(updates, 1);
    assert_eq!(settings.value, 7);
    assert_eq!(runner.platform().commands, 1);
    assert_eq!(runner.take_cancellation(), None);
    runner.interface_mut().held = false;
    finish(&mut runner, &mut settings);
    assert!(
        StdString::from_utf8_lossy(&runner.interface_mut().output)
            .ends_with("\nOutput cancelled: receiver stalled\n> ")
    );
}

#[test]
fn short_pause_does_not_cancel_and_progress_resets_the_limit() {
    let mut settings = TestSettings::default();
    let mut line = [0; 128];
    let mut buffer = [0; 512];
    let mut runner = Runner::new_nonblocking(
        TestPlatform::<Port>::default(),
        &mut line,
        &mut buffer,
        &mut settings,
    )
    .unwrap();
    runner.set_stall_limit(NonZeroU16::new(3).unwrap());
    runner.interface_mut().input.extend(b"get\r");
    for _ in 0..4 {
        runner.interface_mut().held = true;
        for _ in 0..2 {
            runner.poll(&mut settings).unwrap();
        }
        runner.interface_mut().held = false;
        runner.poll(&mut settings).unwrap();
        assert_eq!(runner.take_cancellation(), None);
    }
    finish(&mut runner, &mut settings);
    assert_eq!(runner.take_cancellation(), None);
}

#[test]
fn explicit_cancel_allows_a_fresh_get_without_old_response_tail() {
    let mut settings = TestSettings::default();
    let mut line = [0; 128];
    let mut buffer = [0; 512];
    let mut runner = Runner::new_nonblocking(
        TestPlatform::<Port>::default(),
        &mut line,
        &mut buffer,
        &mut settings,
    )
    .unwrap();
    runner.interface_mut().input.extend(b"get\r");
    runner.poll(&mut settings).unwrap();
    assert!(runner.output_pending());
    runner.cancel_output();
    assert_eq!(runner.take_cancellation(), Some(Cancellation::Requested));
    runner.interface_mut().output.clear();
    runner.interface_mut().input.extend(b"get /value\r");
    finish(&mut runner, &mut settings);
    let text = StdString::from_utf8_lossy(&runner.interface_mut().output);
    assert!(text.starts_with("\nOutput cancelled\n> "));
    assert!(!text.contains("/items/"));
    assert!(text.ends_with("/value: 0 [default] [not stored]\n\n> "));
}

#[test]
fn session_reset_discards_old_rx_and_erases_a_partial_line_without_execution() {
    let mut settings = TestSettings::default();
    let mut line = [0; 512];
    let mut buffer = [0; 512];
    let mut runner = Runner::new_nonblocking(
        TestPlatform::<Port>::default(),
        &mut line,
        &mut buffer,
        &mut settings,
    )
    .unwrap();
    runner.observe_session(true, true);
    runner.interface_mut().input.extend(b"platform reset");
    runner
        .interface_mut()
        .input
        .extend(core::iter::repeat_n(b' ', 200));
    finish(&mut runner, &mut settings);
    // Neither the partial line nor buffered old-session commands may run.
    runner.interface_mut().input.extend(b"\rset /value 99\r");
    runner.observe_session(false, false);
    assert_eq!(runner.take_cancellation(), Some(Cancellation::SessionReset));
    finish(&mut runner, &mut settings);
    assert_eq!(settings.value, 0);
    assert_eq!(runner.platform().commands, 0);
    runner.observe_session(true, false);
    runner.interface_mut().input.extend(b"set /value 11\r");
    assert_eq!(finish(&mut runner, &mut settings), 1);
    assert_eq!(settings.value, 11);
    assert_eq!(runner.platform().commands, 0);
}

#[test]
fn dtr_falling_edge_cancels_once_but_dtr_is_not_required() {
    let mut settings = TestSettings::default();
    let mut line = [0; 128];
    let mut buffer = [0; 512];
    let mut runner = Runner::new_nonblocking(
        TestPlatform::<Port>::default(),
        &mut line,
        &mut buffer,
        &mut settings,
    )
    .unwrap();
    runner.observe_session(true, false);
    runner.interface_mut().input.extend(b"get\r");
    runner.poll(&mut settings).unwrap();
    runner.observe_session(true, false);
    assert_eq!(runner.take_cancellation(), None);
    runner.observe_session(true, true);
    runner.observe_session(true, false);
    assert_eq!(runner.take_cancellation(), Some(Cancellation::SessionReset));
    runner.observe_session(true, false);
    assert_eq!(runner.take_cancellation(), None);
    runner.interface_mut().output.clear();
    finish(&mut runner, &mut settings);
    assert_eq!(runner.interface_mut().output, b"\n> ");
    runner.interface_mut().input.extend(b"get /value\r");
    finish(&mut runner, &mut settings);
    assert!(
        StdString::from_utf8_lossy(&runner.interface_mut().output)
            .ends_with("/value: 0 [default] [not stored]\n\n> ")
    );
}
