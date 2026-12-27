use anyhow::Result;
use clap::{Parser, Subcommand};
use usb_core::{DeviceFilter, Host};

#[cfg(feature = "backend-nusb")]
type DefaultBackend = usb_core::nusb_backend::NusbBackend;
#[cfg(all(not(feature = "backend-nusb"), feature = "backend-rusb"))]
type DefaultBackend = usb_core::rusb_backend::RusbBackend;

fn make_host() -> Result<Host<DefaultBackend>> {
    #[cfg(feature = "backend-nusb")]
    {
        return Ok(Host::new()?);
    }
    #[cfg(all(not(feature = "backend-nusb"), feature = "backend-rusb"))]
    {
        return Ok(Host::from_backend(
            usb_core::rusb_backend::RusbBackend::new()?,
        ));
    }
    #[allow(unreachable_code)]
    Err(anyhow::anyhow!("no usb backend feature enabled"))
}

mod tree;
mod tui;

#[derive(Parser, Debug)]
#[command(
    name = "usb-cli",
    about = "lsusb + usbmon style tool built on usb-core"
)]
struct Cli {
    /// Output JSON instead of human-readable text.
    #[arg(long, global = true)]
    json: bool,

    #[command(subcommand)]
    command: Command,
}

#[derive(Subcommand, Debug)]
enum Command {
    /// List connected USB devices.
    List {
        /// Filter by VID (hex, e.g. 1a86).
        #[arg(long, value_parser = parse_hex16)]
        vid: Option<u16>,
        /// Filter by PID (hex).
        #[arg(long, value_parser = parse_hex16)]
        pid: Option<u16>,
    },
    /// Show device tree with descriptors.
    Tree {
        /// Filter by VID (hex).
        #[arg(long, value_parser = parse_hex16)]
        vid: Option<u16>,
        /// Filter by PID (hex).
        #[arg(long, value_parser = parse_hex16)]
        pid: Option<u16>,
    },
    /// Watch hotplug events (connect/disconnect).
    Watch {
        /// Filter by VID (hex).
        #[arg(long, value_parser = parse_hex16)]
        vid: Option<u16>,
        /// Filter by PID (hex).
        #[arg(long, value_parser = parse_hex16)]
        pid: Option<u16>,
    },
    /// Interactive TUI (device tree + live hotplug).
    Tui,
    /// Decode a standard control request by name.
    DecodeControl {
        /// Request name (get_descriptor, set_configuration, get_status, set_feature, clear_feature).
        name: String,
        /// Optional value (hex).
        #[arg(long, value_parser = parse_hex16)]
        value: Option<u16>,
        /// Optional index (hex).
        #[arg(long, value_parser = parse_hex16)]
        index: Option<u16>,
        /// Optional length.
        #[arg(long)]
        length: Option<u16>,
    },
    /// Probe a connected ST-Link and print version/mode/target voltage.
    StlinkInfo,
    /// Probe a connected Saleae Logic 8 and print firmware/version info.
    SaleaeInfo,
}

fn parse_hex16(s: &str) -> std::result::Result<u16, String> {
    let s = s.trim_start_matches("0x").trim_start_matches("0X");
    u16::from_str_radix(s, 16).map_err(|e| e.to_string())
}

#[tokio::main]
async fn main() -> Result<()> {
    tracing_subscriber::fmt()
        .with_env_filter(tracing_subscriber::EnvFilter::from_default_env())
        .with_writer(std::io::stderr)
        .init();

    let cli = Cli::parse();
    match cli.command {
        Command::List { vid, pid } => {
            let host = make_host()?;
            let mut devices = host.enumerate().await?;
            if let Some(vid) = vid {
                devices.retain(|d| d.vid == vid);
            }
            if let Some(pid) = pid {
                devices.retain(|d| d.pid == pid);
            }
            if cli.json {
                println!("{}", serde_json::to_string_pretty(&devices)?);
            } else {
                for d in &devices {
                    println!("{}", tree::format_device_line(d));
                }
                if devices.is_empty() {
                    eprintln!("no devices found");
                }
            }
        }
        Command::Tree { vid, pid } => {
            let host = make_host()?;
            let mut devices = host.enumerate().await?;
            if let Some(vid) = vid {
                devices.retain(|d| d.vid == vid);
            }
            if let Some(pid) = pid {
                devices.retain(|d| d.pid == pid);
            }
            if cli.json {
                println!("{}", serde_json::to_string_pretty(&devices)?);
            } else {
                for d in &devices {
                    print!("{}", tree::format_device_tree(d));
                }
            }
        }
        Command::Watch { vid, pid } => {
            let host = make_host()?;
            let filter = DeviceFilter {
                vid,
                pid,
                ..Default::default()
            };
            let mut watch = host.watch(vec![filter])?;
            println!("watching for USB hotplug events (Ctrl+C to stop)...");
            loop {
                let ev = usb_core::backend::HotplugWatch::next(&mut watch).await;
                let Some(ev) = ev else { break };
                match ev {
                    usb_core::HotplugEvent::Arrived(info) => {
                        println!("[+] {}", tree::format_device_line(&info))
                    }
                    usb_core::HotplugEvent::Left(id) => println!(
                        "[-] bus={} addr={} key={}",
                        id.bus, id.address, id.backend_key
                    ),
                    _ => println!("[?] unknown hotplug event"),
                }
            }
        }
        Command::Tui => {
            tui::run().await?;
        }
        Command::DecodeControl {
            name,
            value,
            index,
            length,
        } => {
            print_control_decode(&name, value, index, length);
        }
        Command::StlinkInfo => {
            let host = make_host()?;
            let st = usb_drivers::stlink::StLink::open_first(&host).await?;
            let ver = st.get_version().await?;
            let mode = st.current_mode().await?;
            let mv = st.get_target_voltage_millivolts().await.ok();
            let idcode = st.read_core_id().await.ok();
            if cli.json {
                println!(
                    "{}",
                    serde_json::json!({
                        "pid": format!("0x{:04x}", st.pid()),
                        "version": {
                            "stlink": ver.stlink,
                            "jtag": ver.jtag,
                            "swim": ver.swim,
                            "msd": ver.msd,
                            "bridge": ver.bridge,
                            "vid": format!("0x{:04x}", ver.vid),
                            "pid": format!("0x{:04x}", ver.pid),
                        },
                        "mode": format!("{mode:?}"),
                        "target_mv": mv,
                        "core_id": idcode.map(|v| format!("0x{v:08x}")),
                    })
                );
            } else {
                println!("ST-Link PID: 0x{:04x}", st.pid());
                println!(
                    "Version: stlink={} jtag={} swim={} msd={} bridge={} (vid=0x{:04x} pid=0x{:04x})",
                    ver.stlink, ver.jtag, ver.swim, ver.msd, ver.bridge, ver.vid, ver.pid
                );
                println!("Mode: {mode:?}");
                match mv {
                    Some(mv) => println!("Target voltage: {mv} mV"),
                    None => println!("Target voltage: unavailable"),
                }
                match idcode {
                    Some(id) => println!("Core ID: 0x{id:08x}"),
                    None => println!("Core ID: unavailable"),
                }
            }
        }
        Command::SaleaeInfo => {
            let host = make_host()?;
            let logic = usb_drivers::saleae::Logic::open_first(&host).await?;
            let fw = logic.get_firmware_version().await.ok();
            let revid = logic.get_revid().await.ok();
            if cli.json {
                println!(
                    "{}",
                    serde_json::json!({
                        "model": format!("{:?}", logic.model()),
                        "firmware": fw.map(|v| format!("{}.{}", v.major, v.minor)),
                        "revid": revid,
                    })
                );
            } else {
                println!("Saleae model: {:?}", logic.model());
                if let Some(v) = fw {
                    println!("Firmware: {}.{}", v.major, v.minor);
                }
                if let Some(r) = revid {
                    println!("REVID: 0x{r:02x}");
                }
            }
        }
    }
    Ok(())
}

fn print_control_decode(name: &str, value: Option<u16>, index: Option<u16>, length: Option<u16>) {
    let name = name.to_ascii_lowercase();
    let (bm, brequest, wvalue, windex, wlength, desc) = match name.as_str() {
        "get_descriptor" => (
            0x80u8,
            0x06u8,
            value.unwrap_or(0x0100),
            index.unwrap_or(0),
            length.unwrap_or(18),
            "Standard GET_DESCRIPTOR (device)",
        ),
        "set_configuration" => (
            0x00,
            0x09,
            value.unwrap_or(1),
            0,
            0,
            "Standard SET_CONFIGURATION",
        ),
        "get_configuration" => (0x80, 0x08, 0, 0, 1, "Standard GET_CONFIGURATION"),
        "get_status" => (0x80, 0x00, 0, index.unwrap_or(0), 2, "Standard GET_STATUS"),
        "set_feature" => (
            0x00,
            0x03,
            value.unwrap_or(0),
            index.unwrap_or(0),
            0,
            "Standard SET_FEATURE",
        ),
        "clear_feature" => (
            0x00,
            0x01,
            value.unwrap_or(0),
            index.unwrap_or(0),
            0,
            "Standard CLEAR_FEATURE",
        ),
        "set_interface" => (
            0x01,
            0x0B,
            value.unwrap_or(0),
            index.unwrap_or(0),
            0,
            "Standard SET_INTERFACE",
        ),
        _ => {
            eprintln!(
                "unknown request '{name}'. known: get_descriptor, set_configuration, get_configuration, get_status, set_feature, clear_feature, set_interface"
            );
            std::process::exit(2);
        }
    };
    println!("{desc}");
    println!("  bmRequestType: 0x{bm:02X} ({})", decode_bm(bm));
    println!("  bRequest:      0x{brequest:02X}");
    println!("  wValue:        0x{wvalue:04X}");
    println!("  wIndex:        0x{windex:04X}");
    println!("  wLength:       {wlength}");
}

fn decode_bm(bm: u8) -> String {
    let dir = if bm & 0x80 != 0 {
        "DEV->HOST"
    } else {
        "HOST->DEV"
    };
    let ty = match (bm >> 5) & 0x3 {
        0 => "Standard",
        1 => "Class",
        2 => "Vendor",
        _ => "Reserved",
    };
    let rcpt = match bm & 0x1f {
        0 => "Device",
        1 => "Interface",
        2 => "Endpoint",
        3 => "Other",
        _ => "Reserved",
    };
    format!("{dir}, {ty}, {rcpt}")
}
