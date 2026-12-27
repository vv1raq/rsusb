#![cfg(all(target_os = "windows", feature = "backend-nusb"))]

use std::time::Duration;
use usb_core::{DeviceFilter, Host};

/// Manual smoke test: runs on Windows with nusb backend.
/// Safe by default: enumerate/open/read metadata only (no claim/reset/write).
///
/// Run:
/// `cargo test -p rsusb-core --features backend-nusb --test windows_nusb_smoke -- --ignored --nocapture`
#[tokio::test]
#[ignore]
async fn windows_nusb_enumerate_open_smoke() {
    let host = Host::new().expect("nusb host");
    let caps = host.capabilities();
    eprintln!("caps={caps:?}");
    assert!(caps.enumerate);

    let devices = host.enumerate().await.expect("enumerate");
    eprintln!("devices={}", devices.len());
    for d in &devices {
        eprintln!(
            "{:04x}:{:04x} bus={} addr={} serial={:?} product={:?} manufacturer={:?}",
            d.vid, d.pid, d.id.bus, d.id.address, d.serial, d.product, d.manufacturer
        );
    }

    // Open a few devices read-only. Avoid claiming interfaces or resetting.
    for d in devices.iter().take(5) {
        match host.open_id(&d.id).await {
            Ok(dev) => {
                let active = dev.active_configuration().await.ok();
                let desc = dev.descriptor();
                eprintln!(
                    "opened {:04x}:{:04x} active={:?} bcd={:04x} class={:02x}",
                    desc.id_vendor, desc.id_product, active, desc.bcd_device, desc.device_class
                );
            }
            Err(e) => {
                eprintln!("open {:04x}:{:04x} failed: {e}", d.vid, d.pid);
            }
        }
    }
}

/// Manual smoke test: hotplug watch creation on Windows/nusb.
#[tokio::test]
#[ignore]
async fn windows_nusb_hotplug_watch_smoke() {
    let host = Host::new().expect("nusb host");
    let _watch = host.watch(vec![DeviceFilter::any()]).expect("watch");
    tokio::time::sleep(Duration::from_millis(100)).await;
}
