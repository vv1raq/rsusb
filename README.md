# rsusb

[![Crates.io](https://img.shields.io/crates/v/rsusb-core.svg)](https://crates.io/crates/rsusb-core)
[![Docs.rs](https://docs.rs/rsusb-core/badge.svg)](https://docs.rs/rsusb-core)
[![License](https://img.shields.io/badge/license-MIT%2FApache--2.0-blue.svg)](LICENSE-MIT)

Cross-platform async user-space USB stack in Rust.

## Installation

### CLI & TUI tool (`usb-cli`)

```sh
cargo install rsusb-cli
```

### Library (`Cargo.toml`)

```toml
[dependencies]
usb-core = { package = "rsusb-core", version = "0.1", features = ["backend-nusb"] }
usb-drivers = { package = "rsusb-drivers", version = "0.1" }
```

`libusb` gives you a C API with manual memory/lifetime rules and no transfer-direction safety. `rsusb` provides a safe, typestate-driven async API over a pure-Rust backend (`nusb`) with an optional `rusb`/libusb compatibility backend.

## Workspace structure

```text
rsusb/
  Cargo.toml                  # workspace
  rust-toolchain.toml
  .github/workflows/ci.yml
  crates/
    usb-core/                 # core: backend traits, typestate API, control, hotplug, iso
    usb-drivers/              # device drivers on top of usb-core
    usb-cli/                  # lsusb/usbmon-style CLI + TUI
  examples/
    bulk_echo.rs
    ch340_serial.rs
    hotplug_watch.rs
```

### Crates and responsibilities

| Crate | Responsibility | Key deps |
|---|---|---|
| `usb-core` | Backend abstraction, typestate device/interface/endpoint, control builder, hotplug, isochronous API, errors, device reset | `nusb` (opt, primary production backend), `rusb` (opt, legacy libusb compatibility backend), `tokio` (opt), `futures-core`, `thiserror`, `bytes` |
| `usb-drivers` | FTDI, CH34x (CH340/341/342/343), ST-Link, Saleae Logic/Logic16/Logic Pro drivers | `usb-core` |
| `usb-cli` | `list`/`tree`/`watch`/`decode-control`/`tui` | `clap`, `ratatui`, `crossterm`, `usb-core` |

### Feature flags (`usb-core`)

| Feature | Default | Meaning |
|---|---:|---|
| `rt-tokio` | yes | Tokio integration (required by all async backends and `test-util`) |
| `backend-nusb` | no (enabled in CLI by default) | Pure-Rust `nusb` backend, primary production path for Windows/Linux/macOS (implies `rt-tokio`) |
| `backend-rusb` | no | Legacy libusb compatibility backend via `rusb` (implies `rt-tokio`) |
| `iso` | no | Compatibility feature flag (isochronous API is available in `usb-core`; backend ISO queue support depends on backend) |
| `test-util` | no | Mock backend for unit/integration tests (implies `rt-tokio`) |

## libusb parity status (target contract)

This table tracks the goal of being a practical replacement for `libusb` in Rust-first user-space USB apps.

| Area | Status | Notes / current contract |
|---|---|---|
| Device enumeration | ✅ Implemented | `Host::enumerate()` returns `DeviceInfo` snapshots (VID/PID/serial/strings/speed/config descriptors). |
| Open by id/filter | ✅ Implemented | `Host::open` / `open_id`; runtime `DeviceId` is stable-ish (not guaranteed across replug on all platforms). |
| Device descriptor/config descriptors | ✅ Implemented | Descriptor snapshots are exposed via `UsbDevice`/`DeviceInfo`. |
| Active config get/set | ✅ Implemented | `active_configuration()` / `configure()` / `set_configuration()` (backend). |
| Claim/release interface | ✅ Implemented | Typestate `Interface<_, Unclaimed/Claimed>`; release on drop (best-effort). |
| Alternate setting | ✅ Implemented | `claim_interface_with_alt`, `Interface::set_alt_setting()`. |
| Control transfers (EP0) | ✅ Implemented | Typed control builder + raw `control_in/out`; timeout passed to backend. |
| Bulk IN/OUT | ✅ Implemented | Typed endpoints + `submit` futures; returns `(buffer, Result<usize>)` for reuse. |
| Interrupt IN/OUT | ✅ Implemented | Typed endpoints + `submit` futures. |
| Clear halt / reset device | ✅ Implemented (API) | `clear_halt()` and `reset_device()/UsbDevice::reset()`; backend/platform behavior may invalidate handle after reset. |
| Hotplug watch | ✅ Implemented (nusb) | `Host::watch()` stream (`Arrived`/`Left`). Requires backend support. |
| Cancel/timeout semantics | ⚠️ Partial | Futures should resolve with `Cancelled`/`Timeout`/`Disconnected` (no hang). Per-transfer cancel token exists; behavior is backend-dependent and needs more conformance tests. |
| Isochronous IN/OUT (real queues) | ❌ Not complete | Core ISO types/streams exist; mock ISO works; `nusb 0.2.10` has no ISO queue API (`Unsupported`); `rusb` ISO not implemented yet (legacy path). |
| Kernel driver detach/attach | ❌ Not exposed | rusb may detach opportunistically in some cases; no explicit cross-platform API yet. |
| Full libusb option/config parity | ❌ Not complete | No full 1:1 libusb options API (timeouts/global config/debug/context options/etc.). |
| Cross-platform production validation | ⚠️ Partial | CI covers fmt/clippy/tests/docs; real hardware validation is limited.

### Transfer/error semantics (current contract)

- **No panics for expected failures**: operations return `Result<_, UsbError>`.
- **Timeouts**: transfer/control calls take a `Duration`; backends map timeouts to `UsbError::Timeout`.
- **Cancellation**: dropping a transfer future should request cancellation; pending futures must resolve (no hang) with `Cancelled`/`Disconnected`/error.
- **Disconnects**: any in-flight or subsequent operation may return `UsbError::Disconnected`.
- **Short packets**: returned `Ok(n)` may be shorter than requested (caller decides how to handle).
- **ISO packets**: per-packet status distinguishes `Ok` / `Missed` / `TransactionError` / `Cancelled`.
- **Unsupported**: backends return `UsbError::Unsupported` for unavailable platform/backend features (e.g. nusb ISO queues).

## Key types and traits (core)

```rust
// error
pub enum UsbError { NotFound(&'static str), Access, Disconnected, Cancelled, Timeout(Duration), Stall{endpoint}, Protocol(String), NoEndpoint{addr}, Busy(u8), Unsupported(&'static str), /* ... */ }

// backend (internal boundary)
pub trait Backend { type Device: DeviceHandle<Backend=Self>; type Hotplug: HotplugWatch; /* enumerate/open/watch */ }
pub trait DeviceHandle { /* id/info/descriptor, set_configuration, claim_interface, control_in/out */ }
pub trait InterfaceHandle { /* bulk_in/out, interrupt_in/out, clear_halt, release */ }
pub trait BulkInPipe  { fn submit(&self, buf: Vec<u8>, timeout: Duration) -> impl Future<Output=(Vec<u8>, Result<usize>)> + Send; fn cancel_all(&self); }
pub trait BulkOutPipe { /* same, write */ }
pub trait HotplugWatch { fn next(&mut self) -> impl Future<Output = Option<HotplugEvent>> + Send; }

// typestate
pub mod device::state { pub struct Open; pub struct Active { configuration: u8 } }
pub struct UsbDevice<B: Backend, S = state::Open> { /* ... */ }
impl<B> UsbDevice<B, state::Open> {
    pub async fn configure(self, cfg: u8) -> Result<UsbDevice<B, state::Active>>;
    pub async fn into_active(self) -> Result<UsbDevice<B, state::Active>>;
    pub fn control(&self) -> ControlPipe<'_, B>;
}
impl<B> UsbDevice<B, state::Active> {
    pub async fn claim_interface(&self, n: u8) -> Result<Interface<B, Unclaimed>>;
}

pub mod interface::state { pub struct Unclaimed; pub struct Claimed; }
pub struct Interface<B: Backend, S, const N: u8 = 0> { /* ... */ }
impl<B> Interface<B, Unclaimed> { pub async fn activate(self) -> Result<Interface<B, Claimed>>; }
impl<B> Interface<B, Claimed> {
    pub fn bulk_in(&self, addr: u8)  -> Result<Endpoint<B, Bulk, In>>;
    pub fn bulk_out(&self, addr: u8) -> Result<Endpoint<B, Bulk, Out>>;
    pub fn endpoint<T: TransferType, D: Direction>(&self, addr: EndpointAddr) -> Result<Endpoint<B, T, D>>;
}

pub struct Endpoint<B: Backend, T: TransferType, D: Direction> { /* ... */ }
impl<B> Endpoint<B, Bulk, In>  { pub async fn read(&self, buf: &mut [u8], t: Duration) -> Result<usize>; pub fn cancel(&self); }
impl<B> Endpoint<B, Bulk, Out> { pub async fn write(&self, data: &[u8], t: Duration) -> Result<usize>; pub async fn write_all(...); pub fn cancel(&self); }
// No write() for Bulk<In>, no read() for Bulk<Out> — does not compile.

// control
pub struct ControlRequest<D> { /* bmRequestType/bRequest/wValue/wIndex/wLength */ }
impl ControlRequest<In>  { pub fn new(ty, recipient, req) -> Self; pub fn value(...).index(...).length(...).build(); }
impl ControlRequest<Out> { pub fn new(ty, recipient, req) -> Self; pub fn value(...).index(...).build(); }
impl ControlPipe<'_, B>  {
    pub async fn in_transfer(&self, req: ControlRequest<In>) -> Result<Vec<u8>>;
    pub async fn out_transfer(&self, req: ControlRequest<Out>, data: &[u8]) -> Result<usize>;
}
```

## Typestate usage example

```rust
use std::time::Duration;
use usb_core::{Host, DeviceFilter, ControlRequest, RequestType, Recipient};
use usb_core::endpoint::{Bulk, In, Out};

# async fn demo() -> usb_core::Result<()> {
let host = Host::new()?;
let dev = host.open(&DeviceFilter::vid_pid(0x1A86, 0x7523)).await?;

// EP0 control is available in Open state.
let _desc = dev.control().in_transfer(
    ControlRequest::<usb_core::control::In>::new(RequestType::Standard, Recipient::Device, 0x06)
        .value(0x0100).length(18)
).await?;

// Open -> Active (consumes Open device; cannot forget to configure).
let dev = dev.into_active().await?;

// Active -> claim -> Claimed.
let iface = dev.claim_interface(0).await?.activate_default().await?;

let ep_in  = iface.bulk_in(0x82)?;  // Endpoint<_, Bulk, In>
let ep_out = iface.bulk_out(0x02)?; // Endpoint<_, Bulk, Out>

ep_out.write_all(b"ping", Duration::from_secs(1)).await?;
let mut buf = [0u8; 64];
let n = ep_in.read(&mut buf, Duration::from_secs(1)).await?;

// Compile errors (by design):
// ep_in.write_all(b"x", Duration::from_secs(1)).await?;  // no method on Bulk<In>
// let bad = iface.bulk_out(0x82)?;                        // runtime: wrong direction
# Ok(()) }
```

## CH34x (CH340/CH341/CH342/CH343) driver

See [`crates/usb-drivers/src/ch34x/mod.rs`](crates/usb-drivers/src/ch34x/mod.rs).

Production-ready WCH USB-UART driver built on `usb-core` (typestate device/interface/endpoints + vendor control).

Features:
- Open by first match, by `DeviceId`, or by serial (`VID 0x1A86`, known CH34x PIDs)
- Chip version read + variant detection (`CH340`/`CH341`/`CH342`/`CH343`) with chip-specific default clock
- UART config: baud rate, 5/6/7/8 data bits, parity (none/odd/even/mark/space), 1/2 stop bits
- Baud encoding with divisor calculation and tolerance check (`UnsupportedBaud` on invalid/out-of-range rates)
- Modem control: DTR/RTS/break (`set_dtr`, `set_rts`, `set_break`, `set_modem_control`)
- Status and flow helpers: `get_status()` (CTS/DSR/DCD/RI + line status/errors), `flush()` (wait for TEMT)
- Bulk endpoint autodiscovery from descriptors, configurable transfer timeout
- Typed bulk I/O (`read` / `write` / `write_all`); errors preserve USB disconnect/cancel semantics

```rust
use usb_core::Host;
use usb_drivers::ch34x::{Ch340, DataBits, Parity, SerialConfig, StopBits};

# async fn demo() -> Result<(), Box<dyn std::error::Error>> {
let host = Host::new()?;
let mut uart = Ch340::open_first(&host).await?; // or: open_by_serial / open_id

uart.set_timeout(std::time::Duration::from_secs(2));
uart.set_config(SerialConfig {
    baud: 115_200,
    data_bits: DataBits::Eight,
    parity: Parity::None,
    stop_bits: StopBits::One,
}).await?;
uart.set_modem_control(true, true).await?; // DTR, RTS

uart.write_all(b"hello\r\n").await?;
let mut buf = [0u8; 64];
let n = uart.read(&mut buf).await?;

let (_modem, line) = uart.get_status().await?;
if line.thre && line.temt {
    // transmitter idle
}
uart.flush().await?;
# Ok(()) }
```

## FTDI driver

See [`crates/usb-drivers/src/ftdi/mod.rs`](crates/usb-drivers/src/ftdi/mod.rs).

Supported flow (UART/MPSSE):
1. `Host::enumerate()` / filter by FTDI VID `0x0403` (optionally PID).
2. `open_first()` / `open_first_with_pid()` / `open_id()` selects a port (`A`-`D`) and claims the matching interface.
3. Driver detects chip type (`FT232R/BM`, `FT2232D/H`, `FT4232H`, `FT232H`, `FT-X`) from USB descriptors to pick baud/MPSSE clocks.
4. Bulk endpoints are discovered from descriptors (fallback to FTDI convention).
5. UART mode: `configure_uart()` / `set_baud()`, modem control (`set_dtr`/`set_rts`), flow control, latency timer, purge/reset.
6. Bulk I/O: `read()` strips FTDI's 2-byte modem/line status prefix per packet; `read_with_status()` exposes parsed status.
7. MPSSE mode (supported chips): `configure_mpsse()` + `mpsse_command()`/`mpsse_read()` + `sync_mpsse()`.

```rust
use usb_core::Host;
use usb_drivers::ftdi::{FtdiPort, MpsseConfig, Port, UartConfig};

# async fn demo() -> Result<(), Box<dyn std::error::Error>> {
let host = Host::new()?;
let mut port = FtdiPort::open_first(&host, Port::A).await?; // FT232H/FT2232H/FT4232H port A

port.configure_uart(UartConfig {
    baud: 115_200,
    ..Default::default()
}).await?;
port.set_dtr(true).await?;
port.write_all(b"ping").await?;

let mut buf = [0u8; 64];
let (n, modem, line) = port.read_with_status(&mut buf).await?; // status bytes stripped
let _ = (n, modem.cts, line.thre);

// Switch to MPSSE (H-series / FT2232D).
port.configure_mpsse(MpsseConfig {
    clock_hz: 1_000_000,
    ..Default::default()
}).await?;
port.mpsse_command(&[0x80, 0x08, 0x0B]).await?; // example: set ADBUS low
# Ok(()) }
```

## Saleae Logic driver

See [`crates/usb-drivers/src/saleae/mod.rs`](crates/usb-drivers/src/saleae/mod.rs).

Production-ready driver for **original Saleae Logic / Logic 8 (FX2-based, PID `0x3881`)** and fx2lafw-compatible devices using the open vendor protocol.

Features:
- Open by first supported device / `DeviceId` / serial
- Model detection (`Logic8` supported, `Logic16` explicitly unsupported)
- Bulk IN endpoint autodiscovery (fallback `0x82`)
- Firmware version (`CMD_GET_FW_VERSION`) and FX2 REVID (`CMD_GET_REVID_VERSION`) queries
- Capture start (`CMD_START`) with validated sample-rate encoding (48 MHz / 30 MHz clock selection, delay bounds, 8/16-bit mode flag)
- Raw sample streaming: `read_samples`, `read_samples_timeout`, `read_exact`
- `stop()`/`cancel()` and configurable timeout
- Explicit errors for unsupported variant/rate/config/malformed responses

```rust
use usb_core::Host;
use usb_drivers::saleae::{CaptureConfig, Logic};

# async fn demo() -> Result<(), Box<dyn std::error::Error>> {
let host = Host::new()?;
let mut logic = Logic::open_first(&host).await?;

let fw = logic.get_firmware_version().await?;
println!("fw {}.{}", fw.major, fw.minor);

logic.set_timeout(std::time::Duration::from_secs(2));
logic.start(CaptureConfig {
    sample_rate_hz: 24_000_000,
    channels: 8,
}).await?;

let mut buf = [0u8; 4096];
let n = logic.read_samples(&mut buf).await?;
println!("captured {} bytes (8 channels per byte)", n);
logic.stop();
# Ok(()) }
```

Notes:
- Logic 16 / Logic Pro devices use different protocols and are implemented by separate drivers (`saleae::logic16`, `saleae::logic_pro`).

## Saleae Logic 16 driver

See [`crates/usb-drivers/src/saleae/logic16.rs`](crates/usb-drivers/src/saleae/logic16.rs).

Production-ready driver for configured **Saleae Logic 16** devices (`VID 0x21A9`, `PID 0x1001`, FX2 + FPGA) using the open `saleae-logic16` protocol.

Features:
- Open by first device / `DeviceId` / serial
- EP1 command channel with the Logic 16 encrypt/decrypt transport cipher
- EEPROM read, REVID, FPGA register read/write, bootloader return
- FPGA variant detection (original old/new bitstream, MCUPRO preloaded FPGA)
- FPGA bitstream upload/init + FPGA priming/LED setup (bitstream bytes supplied by caller)
- Acquisition setup with validated sample rate (100/160 MHz clock divisors) and channel mask
- Start/abort/status control, overflow detection
- Raw sample capture (`read_samples` / `read_samples_timeout` / `read_exact` / `stop`)
- `SampleDecoder` for interleaved 16-channel `u16` stream decoding

```rust
use usb_core::Host;
use usb_drivers::saleae::logic16::{Logic16, Logic16Config, VoltageRange};

# async fn demo(bitstream_18v: &[u8]) -> Result<(), Box<dyn std::error::Error>> {
let host = Host::new()?;
let mut logic = Logic16::open_first(&host).await?;
logic.set_timeout(std::time::Duration::from_secs(2));
logic.initialize(VoltageRange::V18To33V, Some(bitstream_18v)).await?;

logic.setup_acquisition(Logic16Config {
    sample_rate_hz: 24_000_000,
    channels: 0x0003,
    voltage: VoltageRange::V18To33V,
}).await?;
logic.start_acquisition().await?;

let mut raw = [0u8; 4096];
let n = logic.read_samples(&mut raw).await?;
println!("read {} raw bytes", n);
logic.stop();
# Ok(()) }
```

Notes:
- Requires a configured Logic 16 FX2 device. FX2 firmware and FPGA bitstream files are external resources and are not bundled.

## Saleae Logic Pro 16 driver

See [`crates/usb-drivers/src/saleae/logic_pro.rs`](crates/usb-drivers/src/saleae/logic_pro.rs).

Production-ready driver for **Saleae Logic Pro 16** (`VID 0x21A9`, `PID 0x1006`, FX3 + FPGA) using the open `saleae-logic-pro` protocol.

Features:
- FX3 firmware image loader (`upload_fx3_firmware`) for bootloader-mode devices
- Open by first device / `DeviceId` / serial
- EP1 LFSR-encrypted command transport (stateful cipher)
- Device init: reseed, firmware version, EEPROM serial/magic, ADC init, temperature read
- FPGA bitstream upload/check (bitstream bytes supplied by caller)
- I2C crypto/authentication flow (wake/read/write/random/nonce/sign) to derive capture cipher state
- Capture configuration (supported digital rates: 1/2/2.5/10/25/50 MHz, channel mask)
- Start/stop with status check, raw sample reads/cancel
- `SampleDecoder` for 32-sample-per-word 16-channel stream decoding

```rust
use usb_core::Host;
use usb_drivers::saleae::logic_pro::{LogicPro, LogicProConfig};

# async fn demo(fpga_bitstream: &[u8]) -> Result<(), Box<dyn std::error::Error>> {
let host = Host::new()?;
let mut logic = LogicPro::open_first(&host).await?;
logic.set_timeout(std::time::Duration::from_secs(2));
logic.initialize(Some(fpga_bitstream)).await?;
logic.prepare(LogicProConfig {
    sample_rate_hz: 10_000_000,
    channels: 0x0003,
}).await?;
logic.start().await?;

let mut raw = [0u8; 4096];
let n = logic.read_samples(&mut raw).await?;
println!("read {} raw bytes", n);
logic.stop().await?;
# Ok(()) }
```

Notes:
- FX3 firmware / FPGA bitstream files are external resources and are not bundled.
- Digital capture is implemented; analog channel configuration is out of scope.

## ST-Link driver

See [`crates/usb-drivers/src/stlink/mod.rs`](crates/usb-drivers/src/stlink/mod.rs).

USB transport/debug-primitives driver for **ST-Link V2 / V2-1 / V3** probes (ST VID `0x0483`, supported debug PIDs). The implementation follows the OpenOCD ST-Link protocol for API v2/v3 probes (V1 is not supported).

Features:
- Open by first supported probe / `DeviceId` / serial
- PID-aware endpoint selection (V2 vs V2-1/V3 layouts) with descriptor autodiscovery fallback; optional trace endpoint
- Probe queries: `GET_VERSION`/`GET_VERSION_EX` (cached), mode, target voltage (OpenOCD formula)
- Debug session control: enter SWD/JTAG, exit debug, exit DFU, reset, halt/run/step (DHCSR)
- High-level workflow: `connect_swd` / `connect_jtag` (optional frequency, debug power-up, DPIDR/IDCODE scan, reset policy), `core_halted`, SWO+ITM drain helper
- Core/debug access: core ID (`READ_IDCODES`), read/write 32-bit debug registers (`READ/WRITEDEBUGREG`, 32-bit addr)
- SWD/DP/AP: DAP register access (`READ/WRITE_DAP_REG`), DP SELECT/CTRL/STAT helpers, AP init/close, MEM-AP CSW/TAR/DRW helpers
- Memory access: 8/16/32-bit bulk commands with AP/CSW fields and `GETLASTRWSTATUS(2)`, plus MEM-AP fallback for aligned 32-bit access on unsupported bulk commands
- SWO: start/stop (`START/STOP_TRACE_RX`), trace byte count (`GET_TRACE_NB`), trace bulk reads; ITM packet decoder helper
- Explicit status mapping (`u8` status codes) and typed errors (`StLinkError::{Status, Protocol, UnsupportedVariant, NoEndpoints, Usb}`)

```rust
use usb_core::Host;
use usb_drivers::stlink::{DebugMode, StLink};

# async fn demo() -> Result<(), Box<dyn std::error::Error>> {
let host = Host::new()?;
let mut st = StLink::open_first(&host).await?;
st.set_timeout(std::time::Duration::from_secs(1));

let ver = st.get_version().await?;
println!(
    "stlink v{} jtag={} swim={} msd={} pid=0x{:04x}",
    ver.stlink, ver.jtag, ver.swim, ver.msd, ver.pid
);

st.enter_debug(DebugMode::Swd).await?;
let core_id = st.read_core_id().await?;
let dhcsr = st.read_debug_reg(0xE000_EDF0).await?; // DHCSR
let _ = (core_id, dhcsr);

let word = st.read_mem32(0x2000_0000).await?;
st.write_mem32(0x2000_0000, word).await?;
st.exit_debug().await?;
# Ok(()) }
```

Notes:
- This is a transport/core-command layer for building a higher-level debug stack. It includes SWO/bulk-memory primitives, but not a full OpenOCD/probe-rs feature set (no full JTAG scan/IR-DR engine, ITM decode pipeline, flash algorithms, or production hardware matrix).

## CLI commands

```text
usb-cli list [--vid <hex>] [--pid <hex>] [--json]
usb-cli tree [--vid <hex>] [--pid <hex>] [--json]
usb-cli watch [--vid <hex>] [--pid <hex>]
usb-cli tui
usb-cli decode-control <name> [--value <hex>] [--index <hex>] [--length <n>]
usb-cli stlink-info [--json]
usb-cli saleae-info [--json]
```

Example output:

```text
$ usb-cli list
Bus 001 Device 004: ID 1a86:7523  QinHeng CH340  (serial: 0001, speed: Full)
Bus 001 Device 006: ID 0483:3748  STMicroelectronics STM32 STLink  (serial: 53, speed: Full)

$ usb-cli tree --vid 1a86
Bus 001 Device 004: ID 1a86:7523  QinHeng CH340  (serial: 0001, speed: Full)
  └─ config 1 (attrs=0x80, max_power=100mA)
     └─ iface 0 alt 0 class=0xff subclass=0x01 proto=0x02
        └─ ep 0x82 bulk  IN max_packet=32 interval=0
        └─ ep 0x02 bulk OUT max_packet=32 interval=0

$ usb-cli watch --vid 1a86
watching for USB hotplug events (Ctrl+C to stop)...
[+] Bus 001 Device 004: ID 1a86:7523  QinHeng CH340  (serial: 0001, speed: Full)
[-] bus=1 addr=4 key=42

$ usb-cli decode-control get_descriptor --value 0100 --length 18
Standard GET_DESCRIPTOR (device)
  bmRequestType: 0x80 (DEV->HOST, Standard, Device)
  bRequest:      0x06
  wValue:        0x0100
  wIndex:        0x0000
  wLength:       18
```

**CLI/TUI choice:** default is one-shot scriptable commands (`list/tree/watch/decode-control`) with `--json` for automation. `tui` is an interactive view for live exploration. This keeps the tool composable in shell pipelines (like `lsusb`) while still offering a discoverable interactive mode.

## Non-trivial design notes

- **Hotplug races**: hotplug emits `DeviceId` snapshots; open uses the backend key. Drivers must handle `UsbError::Disconnected` on any in-flight transfer. The mock/backend contract requires pending futures to resolve on disconnect (no hangs).
- **Device identity / reopen**: `DeviceId` is runtime-stable-ish (bus/address/port path/backend key) and may change after replug. For durable reopen, match by VID/PID + serial (and optionally port path) from `DeviceInfo`, then call `Host::open(...)` / `open_id(...)` again after `Arrived` events.
- **Cancellation**: dropping a transfer future requests backend cancellation (`cancel_all`/per-transfer). Interface drop releases the claim and cancels in-flight transfers. No async Drop; release is best-effort/non-blocking.
- **Isochronous**: fixed-layout `IsoInBuffer`/`IsoOutBuffer` (packets + contiguous data) for zero-realloc resubmission. Backend ISO traits expose submit/cancel; `Endpoint` provides typed ISO submit and `IsoInStream` ring resubmission with configurable missed-packet policy (`Report` / `FailStream`). Per-packet status distinguishes `Ok` / `Missed` / `TransactionError` / `Cancelled`. Platform note: real ISO queues depend on backend support (nusb 0.2.x currently reports `Unsupported`; rusb backend is legacy/experimental for ISO; mock backend is fully implemented for tests).
- **Cross-platform**: `nusb` is the primary pure-Rust backend (no libusb). Linux needs udev rules/caps, Windows uses WinUSB/WinUSB-compatible access for generic devices (CH340 often uses vendor driver; FTDI via WinUSB/libusb driver), macOS uses IOUSBHost. `rusb` remains available as an optional legacy libusb compatibility backend. Hotplug is exposed as a stream; unsupported backends return `UsbError::Unsupported`.

### Platform notes (nusb backend)

- **Linux**: user-space USB access typically requires udev rules (or `CAP_SYS_RAWIO`/root). Real smoke probe in this repo is manual (`linux_nusb_smoke`, `--ignored`); CI validates compile/tests.
- **Windows**: generic USB access usually requires a WinUSB-compatible driver/binding for the target interface; some vendor devices (e.g. CH340) use vendor drivers. A safe read-only smoke probe passed on Windows (enumerate/open/active config/descriptor); destructive operations (claim/reset/write) should be tested on a dedicated device.
- **macOS**: uses IOUSBHost via `nusb`; app/tool may need appropriate entitlements/permissions for USB device access depending on distribution/sandboxing. Manual smoke test is provided (`macos_nusb_smoke`, `--ignored`); macOS runtime validation should be run on real hardware.
- **Safety**: `#![forbid(unsafe_code)]` in core/drivers. Any unavoidable unsafe in a future backend adapter must be isolated in a small module with invariants documented and fuzzed.

## Implementation plan

| Phase | Scope | Complexity | Notes |
|---|---|---:|---|
| 1. Core types | error, descriptors, control builder, typestate device/interface/endpoint, mock backend | M | Foundation; compile-time safety tests |
| 2. nusb backend | enumerate/open/control/bulk/interrupt/hotplug/reset mapping, cancellation, hotplug | L | Primary production backend (no libusb). Platform quirks (WinUSB, macOS permissions), ISO queues pending upstream nusb support |
| 3. Hotplug robustness | disconnect race tests, in-flight cancel on remove, id stability | M | Needs real-device soak tests |
| 4. CH340 driver | handshake, baud/LCR encoding variants, read/write API, example | M | Baud formula differs by CH340G/N/K/E |
| 5. FTDI driver | UART + MPSSE, modem/flow/latency control, status-byte stripping, multi-port FT2232/4232 (mock-tested) | M/L | Chip-type baud base differences handled (H-series + legacy) |
| 6. ST-Link | V2/V2-1/V3 USB transport (OpenOCD-compatible APIv2/v3), version/mode/voltage, SWD/JTAG debug, DP/AP/DHCSR, bulk mem + SWO primitives (mock-tested) | L | Missing full flash algorithms, JTAG scan chain, and hardware validation matrix |
| 7. Saleae | Logic 8 (FX2/fx2lafw) + Logic 16 + Logic Pro 16 drivers (capture/config/status, endpoint autodetect, mock-tested) | M/L | FPGA/FX3 firmware images are supplied by caller (not bundled) |
| 8. CLI/TUI | list/tree/watch/json, control decode, TUI polish | S/M | Scriptable first |
| 9. Isochronous | core ISO traits/buffers, endpoint API, ring resubmission, missed-packet policy | L | Core+mock done; nusb 0.2.x lacks ISO queue API (returns `Unsupported`), rusb ISO is legacy/experimental |
| 10. CI/docs/release | clippy/fmt/doc tests, examples, semver policy | S | Doc warnings as errors |

## Development

```sh
cargo fmt --all --check
cargo clippy --workspace --all-targets --features usb-core/test-util -- -D warnings
cargo test --workspace --features usb-core/test-util
cargo doc --workspace --no-deps --features usb-core/test-util
```

## License

MIT OR Apache-2.0
