#![doc = include_str!("../README.md")]
#![no_std]

use embedded_io::{ErrorType, Read, ReadReady, Write};
use heapless::String;
use miniconf::{
    NodeIter, Path, SerdeError, TreeDeserializeOwned, TreeSchema,
    TreeSerialize, ValueError, json_core, postcard,
};

mod interface;
pub use interface::{BestEffortInterface, TryWrite};

const SEPARATOR: char = '/';

/// Specifies the API required for objects that are used as settings with the serial terminal
/// interface.
pub trait Settings:
    TreeSchema + TreeSerialize + TreeDeserializeOwned + Clone
{
    /// Reset the settings to their default values.
    fn reset(&mut self) {}
}

/// Platform support for serial settings.
///
/// Covers platform-specific commands, persistent key-value storage and the
/// Read/Write interface for interaction.
///
/// Assuming there are no unit fields in the `Settings`, the empty value can be
/// used to mark the "cleared" state.
pub trait Platform {
    /// This type specifies the interface to the user, for example, a USB CDC-ACM serial port.
    type Interface: embedded_io::Read
        + embedded_io::ReadReady
        + embedded_io::Write;

    type Error: core::fmt::Debug;

    type Settings: Settings;

    /// Fetch a value from persisten storage
    fn fetch<'a>(
        &mut self,
        buf: &'a mut [u8],
        key: &[u8],
    ) -> Result<Option<&'a [u8]>, Self::Error>;

    /// Store a value to persistent storage
    fn store(
        &mut self,
        buf: &mut [u8],
        key: &[u8],
        value: &[u8],
    ) -> Result<(), Self::Error>;

    /// Remove a key from storage.
    fn clear(&mut self, buf: &mut [u8], key: &[u8]) -> Result<(), Self::Error>;

    /// Execute a platform specific command.
    fn cmd(&mut self, cmd: &str);

    /// Return a mutable reference to the `Interface`.
    fn interface_mut(&mut self) -> &mut Self::Interface;
}

// Enough for a path and three 512-byte serialized values plus annotations.
// Oversized get records produce an explicit diagnostic instead of truncation.
const OUTPUT_CAPACITY: usize = 2048;
const POLL_STEPS: usize = 32;
const POLL_BYTES: usize = 512;

type WriteAttempt<P> =
    fn(
        &mut <P as Platform>::Interface,
        &[u8],
    ) -> Result<usize, <<P as Platform>::Interface as ErrorType>::Error>;

/// Why a resumable response or input line was cancelled.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Cancellation {
    Requested,
    Stalled,
    SessionReset,
}

#[derive(Default)]
struct Output {
    bytes: heapless::Vec<u8, OUTPUT_CAPACITY>,
    sent: usize,
}

impl Output {
    fn clear(&mut self) {
        self.bytes.clear();
        self.sent = 0;
    }
}

impl core::fmt::Write for Output {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        self.bytes
            .extend_from_slice(s.as_bytes())
            .map_err(|_| core::fmt::Error)
    }
}

struct Interface<'a, P: Platform> {
    platform: P,
    buffer: &'a mut [u8],
    updated: bool,
    // One record, never a whole settings dump.
    output: Output,
    get: Option<NodeIter<Path<String<128>>, MAX_DEPTH>>,
    // menu emits its prompt immediately after the callback. Send it after get.
    trailer: heapless::Vec<u8, 16>,
    write_attempt: Option<WriteAttempt<P>>,
    capture: bool,
    muted: bool,
    emitted: usize,
    recovering: bool,
}

impl<'a, P: Platform> Interface<'a, P> {
    fn handle_platform(
        _menu: &menu::Menu<Self, P::Settings>,
        item: &menu::Item<Self, P::Settings>,
        args: &[&str],
        interface: &mut Self,
        _settings: &mut P::Settings,
    ) {
        interface.legacy_output();
        let key = menu::argument_finder(item, args, "cmd").unwrap().unwrap();
        interface.platform.cmd(key)
    }

    fn iter_root<F>(
        key: Option<&str>,
        interface: &mut Self,
        settings: &mut P::Settings,
        mut func: F,
    ) where
        F: FnMut(Path<&str>, &mut Self, &mut P::Settings, &mut P::Settings),
    {
        let iter = if let Some(key) = key {
            match NodeIter::with_root(
                P::Settings::SCHEMA,
                Path::new(key, SEPARATOR),
                SEPARATOR,
            ) {
                Ok(it) => it,
                Err(e) => {
                    writeln!(interface, "Failed to locate `{key}`: {e}")
                        .unwrap();
                    return;
                }
            }
        } else {
            NodeIter::<Path<String<128>>, MAX_DEPTH>::new(
                P::Settings::SCHEMA,
                Default::default(),
                0,
                SEPARATOR,
            )
        };

        let mut defaults = settings.clone();
        defaults.reset();
        for key in iter {
            match key {
                Ok(key) => func(
                    Path::new(key.path.as_str(), SEPARATOR),
                    interface,
                    settings,
                    &mut defaults,
                ),
                Err(depth) => {
                    writeln!(
                        interface,
                        "Failed to build path: no space at depth {depth}"
                    )
                    .unwrap();
                }
            }
        }
    }

    fn handle_get_sync(
        _menu: &menu::Menu<Self, P::Settings>,
        item: &menu::Item<Self, P::Settings>,
        args: &[&str],
        interface: &mut Self,
        settings: &mut P::Settings,
    ) {
        let key = menu::argument_finder(item, args, "path").unwrap();
        Self::iter_root(
            key,
            interface,
            settings,
            |key, interface, settings, defaults| {
                // Get current
                let check = match json_core::get_by_key(
                    settings,
                    key,
                    interface.buffer,
                ) {
                    Err(SerdeError::Value(ValueError::Absent)) => {
                        return;
                    }
                    Err(e) => {
                        writeln!(
                            interface,
                            "Failed to get `{}`: {e}",
                            key.path
                        )
                        .unwrap();
                        return;
                    }
                    Ok(len) => {
                        write!(
                            interface.platform.interface_mut(),
                            "{}: {}",
                            key.path,
                            core::str::from_utf8(&interface.buffer[..len])
                                .unwrap()
                        )
                        .unwrap();
                        yafnv::fnv1a::<u32>(&interface.buffer[..len])
                    }
                };

                // Get default and compare
                match json_core::get_by_key(defaults, key, interface.buffer) {
                    Err(SerdeError::Value(ValueError::Absent)) => {
                        write!(interface, " [default: absent]")
                    }
                    Err(e) => {
                        write!(interface, " [default serialization error: {e}]")
                    }
                    Ok(len) => {
                        if yafnv::fnv1a::<u32>(&interface.buffer[..len])
                            != check
                        {
                            write!(
                                interface.platform.interface_mut(),
                                " [default: {}]",
                                core::str::from_utf8(&interface.buffer[..len])
                                    .unwrap()
                            )
                        } else {
                            write!(interface, " [default]")
                        }
                    }
                }
                .unwrap();

                // Get stored and compare
                match interface
                    .platform
                    .fetch(interface.buffer, key.path.as_bytes())
                {
                    Err(e) => write!(interface, " [fetch error: {e:?}]"),
                    Ok(None) => write!(interface, " [not stored]"),
                    Ok(Some(stored)) => {
                        let slic = ::postcard::de_flavors::Slice::new(stored);
                        // Use defaults as scratch space for postcard->json conversion
                        match postcard::set_by_key(defaults, key, slic) {
                            Err(e) => write!(
                                interface,
                                " [stored deserialize error: {e}]"
                            ),
                            Ok(_rest) => match json_core::get_by_key(
                                defaults,
                                key,
                                interface.buffer,
                            ) {
                                Err(e) => write!(
                                    interface,
                                    " [stored serialization error: {e}]"
                                ),
                                Ok(len) => {
                                    if yafnv::fnv1a::<u32>(
                                        &interface.buffer[..len],
                                    ) != check
                                    {
                                        write!(
                                            interface.platform.interface_mut(),
                                            " [stored: {}]",
                                            core::str::from_utf8(
                                                &interface.buffer[..len]
                                            )
                                            .unwrap()
                                        )
                                    } else {
                                        write!(interface, " [stored]")
                                    }
                                }
                            },
                        }
                    }
                }
                .unwrap();
                writeln!(interface).unwrap();
            },
        );
    }

    fn handle_get(
        menu: &menu::Menu<Self, P::Settings>,
        item: &menu::Item<Self, P::Settings>,
        args: &[&str],
        interface: &mut Self,
        settings: &mut P::Settings,
    ) {
        if interface.write_attempt.is_none() {
            return Self::handle_get_sync(
                menu, item, args, interface, settings,
            );
        }
        interface.recovering = false;
        let key = menu::argument_finder(item, args, "path").unwrap();
        let iter = if let Some(key) = key {
            match NodeIter::with_root(
                P::Settings::SCHEMA,
                Path::new(key, SEPARATOR),
                SEPARATOR,
            ) {
                Ok(iter) => iter,
                Err(e) => {
                    use core::fmt::Write as _;
                    if writeln!(
                        interface.output,
                        "Failed to locate `{key}`: {e}"
                    )
                    .is_err()
                    {
                        interface.output.clear();
                        writeln!(
                            interface.output,
                            "Failed to locate path (diagnostic too long)"
                        )
                        .unwrap();
                    }
                    return;
                }
            }
        } else {
            NodeIter::new(P::Settings::SCHEMA, Default::default(), 0, SEPARATOR)
        };
        interface.get = Some(iter);
    }

    // A bounded record is retained across polls, including partial writes.
    // Settings are sampled per record; the dump is not an atomic snapshot.
    fn render_get(
        &mut self,
        key: Path<&str>,
        settings: &P::Settings,
    ) -> core::fmt::Result {
        use core::fmt::Write as _;
        let mut defaults = settings.clone();
        defaults.reset();
        let defaults = &mut defaults;
        let buffer = &mut *self.buffer;
        let platform = &mut self.platform;
        let output = &mut self.output;
        // Get current
        let check = match json_core::get_by_key(settings, key, buffer) {
            Err(SerdeError::Value(ValueError::Absent)) => {
                return Ok(());
            }
            Err(e) => {
                writeln!(output, "Failed to get `{}`: {e}", key.path)?;
                return Ok(());
            }
            Ok(len) => {
                write!(
                    output,
                    "{}: {}",
                    key.path,
                    core::str::from_utf8(&buffer[..len]).unwrap()
                )?;
                yafnv::fnv1a::<u32>(&buffer[..len])
            }
        };

        // Get default and compare
        match json_core::get_by_key(defaults, key, buffer) {
            Err(SerdeError::Value(ValueError::Absent)) => {
                write!(output, " [default: absent]")
            }
            Err(e) => {
                write!(output, " [default serialization error: {e}]")
            }
            Ok(len) => {
                if yafnv::fnv1a::<u32>(&buffer[..len]) != check {
                    write!(
                        output,
                        " [default: {}]",
                        core::str::from_utf8(&buffer[..len]).unwrap()
                    )
                } else {
                    write!(output, " [default]")
                }
            }
        }?;

        // Get stored and compare
        match platform.fetch(buffer, key.path.as_bytes()) {
            Err(e) => write!(output, " [fetch error: {e:?}]"),
            Ok(None) => write!(output, " [not stored]"),
            Ok(Some(stored)) => {
                let slic = ::postcard::de_flavors::Slice::new(stored);
                // Use defaults as scratch space for postcard->json conversion
                match postcard::set_by_key(defaults, key, slic) {
                    Err(e) => {
                        write!(output, " [stored deserialize error: {e}]")
                    }
                    Ok(_rest) => {
                        match json_core::get_by_key(defaults, key, buffer) {
                            Err(e) => write!(
                                output,
                                " [stored serialization error: {e}]"
                            ),
                            Ok(len) => {
                                if yafnv::fnv1a::<u32>(&buffer[..len]) != check
                                {
                                    write!(
                                        output,
                                        " [stored: {}]",
                                        core::str::from_utf8(&buffer[..len])
                                            .unwrap()
                                    )
                                } else {
                                    write!(output, " [stored]")
                                }
                            }
                        }
                    }
                }
            }
        }?;
        writeln!(output)
    }

    // Mutating callbacks retain their original synchronous output contract.
    fn legacy_output(&mut self) {
        if !self.recovering {
            self.platform
                .interface_mut()
                .write_all(&self.output.bytes[self.output.sent..])
                .unwrap();
            self.output.clear();
        }
        self.capture = false;
    }

    fn handle_clear(
        _menu: &menu::Menu<Self, P::Settings>,
        item: &menu::Item<Self, P::Settings>,
        args: &[&str],
        interface: &mut Self,
        settings: &mut P::Settings,
    ) {
        interface.legacy_output();
        let key = menu::argument_finder(item, args, "path").unwrap();
        Self::iter_root(
            key,
            interface,
            settings,
            |key, interface, settings, defaults| {
                // Get current value checksum
                let slic =
                    ::postcard::ser_flavors::Slice::new(interface.buffer);
                let check = match postcard::get_by_key(settings, key, slic) {
                    Err(SerdeError::Value(ValueError::Absent)) => {
                        return;
                    }
                    Err(e) => {
                        writeln!(
                            interface,
                            "Failed to get {}: {e:?}",
                            key.path
                        )
                        .unwrap();
                        return;
                    }
                    Ok(slic) => yafnv::fnv1a::<u32>(slic),
                };

                // Get default if different
                let slic =
                    ::postcard::ser_flavors::Slice::new(interface.buffer);
                let slic = match postcard::get_by_key(defaults, key, slic) {
                    Err(SerdeError::Value(ValueError::Absent)) => {
                        log::warn!(
                            "Can't clear. Default is absent: `{}`",
                            key.path
                        );
                        None
                    }
                    Err(e) => {
                        writeln!(
                            interface,
                            "Failed to get default `{}`: {e}",
                            key.path
                        )
                        .unwrap();
                        return;
                    }
                    Ok(slic) => {
                        if yafnv::fnv1a::<u32>(slic) != check {
                            Some(slic)
                        } else {
                            None
                        }
                    }
                };

                // Set default
                if let Some(slic) = slic {
                    let slic = ::postcard::de_flavors::Slice::new(slic);
                    match postcard::set_by_key(settings, key, slic) {
                        Err(SerdeError::Value(ValueError::Absent)) => {
                            return;
                        }
                        Err(e) => {
                            writeln!(
                                interface,
                                "Failed to set {}: {e:?}",
                                key.path
                            )
                            .unwrap();
                            return;
                        }
                        Ok(_rest) => {
                            interface.updated = true;
                            writeln!(
                                interface,
                                "Cleared current `{}`",
                                key.path
                            )
                            .unwrap()
                        }
                    }
                }

                // Check for stored
                match interface
                    .platform
                    .fetch(interface.buffer, key.path.as_bytes())
                {
                    Err(e) => {
                        writeln!(
                            interface,
                            "Failed to fetch `{}`: {e:?}",
                            key.path
                        )
                        .unwrap();
                    }
                    Ok(None) => {}
                    // Clear stored
                    Ok(Some(_stored)) => match interface
                        .platform
                        .clear(interface.buffer, key.path.as_bytes())
                    {
                        Ok(()) => {
                            writeln!(interface, "Clear stored `{}`", key.path)
                        }
                        Err(e) => {
                            writeln!(
                                interface,
                                "Failed to clear `{}` from storage: {e:?}",
                                key.path
                            )
                        }
                    }
                    .unwrap(),
                }
            },
        );
        interface.updated = true;
        writeln!(interface, "Some values may require reboot to become active")
            .unwrap();
    }

    fn handle_store(
        _menu: &menu::Menu<Self, P::Settings>,
        item: &menu::Item<Self, P::Settings>,
        args: &[&str],
        interface: &mut Self,
        settings: &mut P::Settings,
    ) {
        interface.legacy_output();
        let key = menu::argument_finder(item, args, "path").unwrap();
        let force = menu::argument_finder(item, args, "force")
            .unwrap()
            .is_some();
        Self::iter_root(
            key,
            interface,
            settings,
            |key, interface, settings, defaults| {
                // Get default value checksum
                let slic =
                    ::postcard::ser_flavors::Slice::new(interface.buffer);
                let mut check = match postcard::get_by_key(defaults, key, slic)
                {
                    // Could also serialize directly into the hasher for all these checksum calcs
                    Ok(slic) => yafnv::fnv1a::<u32>(slic),
                    Err(SerdeError::Value(ValueError::Absent)) => {
                        log::warn!("Default absent: `{}`", key.path);
                        return;
                    }
                    Err(e) => {
                        writeln!(
                            interface,
                            "Failed to get `{}` default: {e:?}",
                            key.path
                        )
                        .unwrap();
                        return;
                    }
                };

                // Get stored value checksum
                match interface
                    .platform
                    .fetch(interface.buffer, key.path.as_bytes())
                {
                    Ok(None) => {}
                    Ok(Some(stored)) => {
                        let stored = yafnv::fnv1a::<u32>(stored);
                        if stored != check {
                            log::debug!(
                                "Stored differs from default: `{}`",
                                key.path
                            );
                        } else {
                            log::debug!(
                                "Stored matches default: `{}`",
                                key.path
                            );
                        }
                        check = stored;
                    }
                    Err(e) => {
                        writeln!(
                            interface,
                            "Failed to fetch `{}`: {e:?}",
                            key.path
                        )
                        .unwrap();
                    }
                }

                // Get value
                let slic =
                    ::postcard::ser_flavors::Slice::new(interface.buffer);
                let value = match postcard::get_by_key(settings, key, slic) {
                    Ok(value) => value,
                    Err(SerdeError::Value(ValueError::Absent)) => {
                        return;
                    }
                    Err(e) => {
                        writeln!(
                            interface,
                            "Could not get `{}`: {e}",
                            key.path
                        )
                        .unwrap();
                        return;
                    }
                };

                // Check for mismatch
                if yafnv::fnv1a::<u32>(value) == check && !force {
                    log::debug!(
                        "Not saving matching default/stored `{}`",
                        key.path
                    );
                    return;
                }
                let len = value.len();
                let (value, rest) = interface.buffer.split_at_mut(len);

                // Store
                match interface.platform.store(rest, key.path.as_bytes(), value) {
                    Ok(_) => writeln!(interface, "`{}` stored", key.path),
                    Err(e) => {
                        writeln!(
                            interface,
                            "Failed to store `{}`: {e:?}",
                            key.path
                        )
                    }
                }
                .unwrap();
            },
        );
        writeln!(interface, "Some values may require reboot to become active")
            .unwrap();
    }

    fn handle_set(
        _menu: &menu::Menu<Self, P::Settings>,
        item: &menu::Item<Self, P::Settings>,
        args: &[&str],
        interface: &mut Self,
        settings: &mut P::Settings,
    ) {
        interface.legacy_output();
        let key = menu::argument_finder(item, args, "path").unwrap().unwrap();
        let value =
            menu::argument_finder(item, args, "value").unwrap().unwrap();

        // Now, write the new value into memory.
        match json_core::set(settings, key, value.as_bytes()) {
            Ok(_) => {
                interface.updated = true;
                writeln!(
                    interface,
                    "Set but not stored. May require store and reboot to activate."
                )
            }
            Err(e) => {
                writeln!(interface, "Failed to set `{key}`: {e:?}")
            }
        }
        .unwrap();
    }

    fn menu() -> menu::Menu<'a, Self, P::Settings> {
        menu::Menu {
            label: "settings",
            items: &[
                &menu::Item {
                    command: "get",
                    help: Some(
                        "List paths and read current, default, and stored values",
                    ),
                    item_type: menu::ItemType::Callback {
                        function: Self::handle_get,
                        parameters: &[menu::Parameter::Optional {
                            parameter_name: "path",
                            help: Some(
                                "The path of the value or subtree to list/read.",
                            ),
                        }],
                    },
                },
                &menu::Item {
                    command: "set",
                    help: Some("Update a value"),
                    item_type: menu::ItemType::Callback {
                        function: Self::handle_set,
                        parameters: &[
                            menu::Parameter::Mandatory {
                                parameter_name: "path",
                                help: Some("The path to set"),
                            },
                            menu::Parameter::Mandatory {
                                parameter_name: "value",
                                help: Some(
                                    "The value to be written, JSON-encoded",
                                ),
                            },
                        ],
                    },
                },
                &menu::Item {
                    command: "store",
                    help: Some("Store values that differ from defaults"),
                    item_type: menu::ItemType::Callback {
                        function: Self::handle_store,
                        parameters: &[
                            menu::Parameter::Named {
                                parameter_name: "force",
                                help: Some(
                                    "Also store values that match defaults",
                                ),
                            },
                            menu::Parameter::Optional {
                                parameter_name: "path",
                                help: Some(
                                    "The path of the value or subtree to store.",
                                ),
                            },
                        ],
                    },
                },
                &menu::Item {
                    command: "clear",
                    help: Some(
                        "Clear active to defaults and remove all stored values",
                    ),
                    item_type: menu::ItemType::Callback {
                        function: Self::handle_clear,
                        parameters: &[menu::Parameter::Optional {
                            parameter_name: "path",
                            help: Some(
                                "The path of the value or subtree to clear",
                            ),
                        }],
                    },
                },
                &menu::Item {
                    command: "platform",
                    help: Some("Platform specific commands"),
                    item_type: menu::ItemType::Callback {
                        function: Self::handle_platform,
                        parameters: &[menu::Parameter::Mandatory {
                            parameter_name: "cmd",
                            help: Some(
                                "The name of the command (e.g. `reboot`, `service`, `dfu`).",
                            ),
                        }],
                    },
                },
            ],
            entry: None,
            exit: None,
        }
    }
}

impl<P: Platform> core::fmt::Write for Interface<'_, P> {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        self.platform
            .interface_mut()
            .write_all(s.as_bytes())
            .or(Err(core::fmt::Error))
    }
}

impl<P: Platform> ErrorType for Interface<'_, P> {
    type Error = <P::Interface as ErrorType>::Error;
}

impl<P: Platform> Write for Interface<'_, P> {
    fn write(&mut self, buf: &[u8]) -> Result<usize, Self::Error> {
        if self.muted {
            return Ok(buf.len());
        }
        if self.get.is_some() {
            // The fixed root menu emits only "\n> " after a get callback.
            self.trailer.extend_from_slice(buf).unwrap();
            return Ok(buf.len());
        }
        if self.capture {
            if self.output.bytes.extend_from_slice(buf).is_ok() {
                return Ok(buf.len());
            }
            // Caller-sized command lines are still accepted. An oversized echo
            // uses legacy Write semantics instead of panicking or growing RAM.
            self.legacy_output();
        }
        let n = self.platform.interface_mut().write(buf)?;
        self.emitted = self.emitted.saturating_add(n);
        Ok(n)
    }

    fn flush(&mut self) -> Result<(), Self::Error> {
        if self.muted || self.capture || self.get.is_some() {
            return Ok(());
        }
        self.platform.interface_mut().flush()
    }
}

/// Max settings depth
pub const MAX_DEPTH: usize = 16;

/// Serial settings menu. `new` preserves synchronous legacy behavior;
/// `new_nonblocking` opts into resumable configuration readout.
pub struct Runner<'a, P: Platform> {
    menu: menu::Runner<'a, Interface<'a, P>, P::Settings, [u8]>,
    line_capacity: usize,
    line_used: usize,
    erase_remaining: usize,
    discard_input: bool,
    stalled_polls: u16,
    stall_limit: core::num::NonZeroU16,
    cancellation: Option<Cancellation>,
    session: Option<(bool, bool)>,
}

impl<'a, P: Platform> Runner<'a, P> {
    /// Construct the original synchronous menu with caller-sized buffers.
    /// No `TryWrite` implementation or new input-size restriction is required.
    pub fn new(
        platform: P,
        line_buf: &'a mut [u8],
        serialize_buf: &'a mut [u8],
        settings: &mut P::Settings,
    ) -> Result<Self, P::Error> {
        Self::construct(platform, line_buf, serialize_buf, settings, None)
    }

    /// Opt into resumable `get` with a fixed 2 KiB record staging area.
    /// Other commands and echoes exceeding the staging area retain the
    /// interface's Write semantics; caller-sized input buffers are supported.
    /// Call `poll` periodically, even without new transport events.
    /// The default no-progress limit is 500 polls (nominally 5 seconds at the
    /// firmware's 10 ms cadence); use `set_stall_limit` to configure it.
    pub fn new_nonblocking(
        platform: P,
        line_buf: &'a mut [u8],
        serialize_buf: &'a mut [u8],
        settings: &mut P::Settings,
    ) -> Result<Self, P::Error>
    where
        P::Interface: TryWrite,
    {
        Self::construct(
            platform,
            line_buf,
            serialize_buf,
            settings,
            Some(<P::Interface as TryWrite>::try_write),
        )
    }

    fn construct(
        platform: P,
        line_buf: &'a mut [u8],
        serialize_buf: &'a mut [u8],
        settings: &mut P::Settings,
        write_attempt: Option<WriteAttempt<P>>,
    ) -> Result<Self, P::Error> {
        assert!(P::Settings::SCHEMA.shape().max_depth <= MAX_DEPTH);
        let line_capacity = line_buf.len();
        Ok(Self {
            menu: menu::Runner::new(
                Interface::menu(),
                line_buf,
                Interface {
                    platform,
                    buffer: serialize_buf,
                    updated: false,
                    output: Output::default(),
                    get: None,
                    trailer: heapless::Vec::new(),
                    write_attempt,
                    capture: false,
                    muted: false,
                    emitted: 0,
                    recovering: false,
                },
                settings,
            ),
            line_capacity,
            line_used: 0,
            erase_remaining: 0,
            discard_input: false,
            stalled_polls: 0,
            stall_limit: core::num::NonZeroU16::new(500).unwrap(),
            cancellation: None,
            session: None,
        })
    }

    pub fn interface_mut(&mut self) -> &mut P::Interface {
        self.menu.interface.platform.interface_mut()
    }

    pub fn platform_mut(&mut self) -> &mut P {
        &mut self.menu.interface.platform
    }
    pub fn platform(&mut self) -> &P {
        &self.menu.interface.platform
    }

    /// Data still owned by the runner, excluding bytes already accepted by USB.
    pub fn output_pending(&self) -> bool {
        self.menu.interface.get.is_some()
            || !self.menu.interface.output.bytes.is_empty()
            || !self.menu.interface.trailer.is_empty()
    }

    /// Maximum consecutive polls with no output progress before cancellation.
    pub fn set_stall_limit(&mut self, limit: core::num::NonZeroU16) {
        self.stall_limit = limit;
    }

    /// Return and clear the most recent cancellation reason.
    pub fn take_cancellation(&mut self) -> Option<Cancellation> {
        self.cancellation.take()
    }

    /// Cancel unsent response data and the partial input line. Queued commands
    /// are left in the transport. Already accepted USB bytes cannot be recalled.
    /// A cancellation notice is retried without preventing command processing.
    pub fn cancel_output(&mut self) {
        self.cancel(Cancellation::Requested);
    }

    /// Abort old-session work and discard input already buffered by the transport.
    /// A physical USB reset also clears the USB driver's queues. A DTR close
    /// only cancels runner-owned data; a host must drain any accepted USB bytes.
    pub fn reset_session(&mut self) {
        self.cancel(Cancellation::SessionReset);
        self.discard_input = true;
    }

    /// Notify the runner after USB polling. Deconfiguration/suspend and a DTR
    /// falling edge end the session. Clients that never assert DTR still work.
    pub fn observe_session(&mut self, configured: bool, dtr: bool) {
        if self.session.is_some_and(|(was_configured, was_dtr)| {
            was_configured && (!configured || (was_dtr && !dtr))
        }) {
            self.reset_session();
        }
        self.session = Some((configured, dtr));
    }

    fn cancel(&mut self, reason: Cancellation) {
        let interface = &mut self.menu.interface;
        interface.get = None;
        interface.output.clear();
        interface.trailer.clear();
        interface.recovering = true;
        let notice: &[u8] = match reason {
            Cancellation::Requested => b"\nOutput cancelled\n> ",
            Cancellation::Stalled => {
                b"\nOutput cancelled: receiver stalled\n> "
            }
            Cancellation::SessionReset => b"\n> ",
        };
        interface.output.bytes.extend_from_slice(notice).unwrap();
        self.erase_remaining = self.line_used;
        self.stalled_polls = 0;
        self.cancellation = Some(reason);
    }

    // Track menu 0.6's byte-oriented line editing so session reset can erase
    // input safely without executing a partially entered command. The menu has
    // no reset API; erasure is silent and consumes the ordinary poll step budget.
    fn input_byte(&mut self, value: u8, settings: &mut P::Settings) {
        self.menu.input_byte(value, settings);
        match value {
            b'\r' => self.line_used = 0,
            b'\n' => {}
            0x08 | 0x7f => self.line_used = self.line_used.saturating_sub(1),
            _ => self.line_used = (self.line_used + 1).min(self.line_capacity),
        }
    }

    /// Process input and return whether settings changed. The resumable get
    /// path has a 32-step/512-byte budget. Echo and other callbacks remain
    /// synchronous; this is not a bound on elapsed CPU or flash-access time.
    pub fn poll(
        &mut self,
        settings: &mut P::Settings,
    ) -> Result<bool, <P::Interface as ErrorType>::Error> {
        self.menu.interface.updated = false;
        self.menu.interface.emitted = 0;
        let Some(write_attempt) = self.menu.interface.write_attempt else {
            while self.erase_remaining > 0 {
                self.menu.interface.muted = true;
                self.input_byte(0x7f, settings);
                self.menu.interface.muted = false;
                self.erase_remaining -= 1;
            }
            while self.interface_mut().read_ready()? {
                let mut buffer = [0; 64];
                let count = self.interface_mut().read(&mut buffer)?;
                if count == 0 {
                    break;
                }
                if !self.discard_input {
                    for &value in &buffer[..count] {
                        self.input_byte(value, settings);
                    }
                }
            }
            self.discard_input = false;
            let interface = &mut self.menu.interface;
            interface
                .platform
                .interface_mut()
                .write_all(&interface.output.bytes)?;
            interface.output.clear();
            interface.recovering = false;
            return Ok(self.menu.interface.updated);
        };

        let mut tx_blocked = false;
        for _ in 0..POLL_STEPS {
            if self.erase_remaining > 0 {
                self.menu.interface.muted = true;
                self.input_byte(0x7f, settings);
                self.menu.interface.muted = false;
                self.erase_remaining -= 1;
                continue;
            }
            if self.discard_input {
                if self.interface_mut().read_ready()? {
                    let mut byte = [0];
                    if self.interface_mut().read(&mut byte)? == 0 {
                        break;
                    }
                    continue;
                }
                self.discard_input = false;
            }
            let interface = &mut self.menu.interface;
            let budget = POLL_BYTES.saturating_sub(interface.emitted);
            if budget == 0 {
                break;
            }
            if !interface.output.bytes.is_empty() && !tx_blocked {
                let output = &mut interface.output;
                let end = output.bytes.len().min(output.sent + budget);
                let n = write_attempt(
                    interface.platform.interface_mut(),
                    &output.bytes[output.sent..end],
                )?;
                if n == 0 {
                    tx_blocked = true;
                    if !interface.recovering {
                        self.stalled_polls =
                            self.stalled_polls.saturating_add(1);
                        if self.stalled_polls >= self.stall_limit.get() {
                            self.cancel(Cancellation::Stalled);
                        }
                        break;
                    }
                    // Recovery notice is best-effort in time, not in data:
                    // retain it, but allow set/platform input while USB is full.
                } else {
                    self.stalled_polls = 0;
                    output.sent += n;
                    interface.emitted += n;
                    if output.sent == output.bytes.len() {
                        output.clear();
                        interface.recovering = false;
                    }
                    continue;
                }
            }
            let interface = &mut self.menu.interface;
            if let Some(iter) = &mut interface.get {
                if !interface.output.bytes.is_empty() {
                    break;
                }
                use core::fmt::Write as _;
                match iter.next() {
                    Some(Ok(key)) => {
                        if interface
                            .render_get(
                                Path::new(key.path.as_str(), SEPARATOR),
                                settings,
                            )
                            .is_err()
                        {
                            interface.output.clear();
                            writeln!(interface.output, "Failed to get `{}`: response exceeds {OUTPUT_CAPACITY}-byte record limit", key.path).unwrap();
                        }
                    }
                    Some(Err(depth)) => {
                        writeln!(
                            interface.output,
                            "Failed to build path: no space at depth {depth}"
                        )
                        .unwrap();
                    }
                    None => {
                        interface.get = None;
                        interface
                            .output
                            .bytes
                            .extend_from_slice(&interface.trailer)
                            .unwrap();
                        interface.trailer.clear();
                    }
                }
                continue;
            }
            if !self.interface_mut().read_ready()? {
                break;
            }
            let mut byte = [0];
            if self.interface_mut().read(&mut byte)? == 0 {
                break;
            }
            self.menu.interface.capture = !self.menu.interface.recovering;
            self.input_byte(byte[0], settings);
            self.menu.interface.capture = false;
        }
        Ok(self.menu.interface.updated)
    }
}

#[cfg(test)]
mod tests;
