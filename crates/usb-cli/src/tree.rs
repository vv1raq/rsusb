use usb_core::descriptors::TransferKind;
use usb_core::device::DeviceInfo;

pub fn format_device_line(d: &DeviceInfo) -> String {
    let name = match (&d.manufacturer, &d.product) {
        (Some(m), Some(p)) => format!("{m} {p}"),
        (None, Some(p)) => p.clone(),
        (Some(m), None) => m.clone(),
        (None, None) => "unknown device".to_string(),
    };
    let serial = d.serial.as_deref().unwrap_or("-");
    format!(
        "Bus {:03} Device {:03}: ID {:04x}:{:04x}  {}  (serial: {}, speed: {:?})",
        d.id.bus, d.id.address, d.vid, d.pid, name, serial, d.speed
    )
}

pub fn format_device_tree(d: &DeviceInfo) -> String {
    let mut out = String::new();
    out.push_str(&format_device_line(d));
    out.push('\n');
    for cfg in &d.configs {
        out.push_str(&format!(
            "  |- config {} (attrs=0x{:02x}, max_power={}mA)\n",
            cfg.configuration_value, cfg.attributes, cfg.max_power_ma
        ));
        for iface in &cfg.interfaces {
            out.push_str(&format!(
                "  |  |- iface {} alt {} class=0x{:02x} subclass=0x{:02x} proto=0x{:02x}\n",
                iface.number, iface.alt_setting, iface.class, iface.subclass, iface.protocol
            ));
            for ep in &iface.endpoints {
                let kind = match ep.kind {
                    TransferKind::Control => "ctrl",
                    TransferKind::Isochronous => "iso",
                    TransferKind::Bulk => "bulk",
                    TransferKind::Interrupt => "intr",
                };
                let dir = match ep.direction {
                    usb_core::descriptors::Dir::In => "IN",
                    usb_core::descriptors::Dir::Out => "OUT",
                };
                out.push_str(&format!(
                    "  |  |  |- ep 0x{:02x} {:>4} {:>3} max_packet={} interval={}\n",
                    ep.address, kind, dir, ep.max_packet_size, ep.interval
                ));
            }
        }
    }
    out
}
