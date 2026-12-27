#![cfg(all(target_os = "linux", feature = "backend-nusb"))]

use std::time::Duration;
use usb_core::{DeviceFilter, Host};

/// Manual smoke test: requires a real USB device on Linux and appropriate permissions.
/// Run with:
/// `cargo test -p rsusb-core --features backend-nusb --test linux_nusb_smoke -- --ignored --nocapture`
#[tokio::test]
#[ignore]
async fn linux_nusb_enumerate_open_control_smoke() {
    let host = Host::new().expect("nusb host");
    let caps = host.capabilities();
    assert!(caps.enumerate);
    let devices = host.enumerate().await.expect("enumerate");
    eprintln!("devices: {}", devices.len());
    for d in &devices {
        eprintln!(
            "{:04x}:{:04x} {:?} serial={:?} name={:?}",
            d.vid, d.pid, d.speed, d.serial, d.product
        );
    }
    if let Some(dev) = devices.first() {
        let opened = host.open_id(&dev.id).await.expect("open");
        let _ = opened.active_configuration().await;
        let _desc = opened.descriptor().clone();
        // Best-effort: GET_DESCRIPTOR(device) via typed control pipe would need active config;
        // this smoke test validates enumerate/open path on Linux/nusb.
    }
}

/// Manual smoke test for hotplug stream creation on Linux/nusb.
#[tokio::test]
#[ignore]
async fn linux_nusb_hotplug_watch_smoke() {
    let host = Host::new().expect("nusb host");
    let _watch = host.watch(vec![DeviceFilter::any()]).expect("watch");
    tokio::time::sleep(Duration::from_millis(100)).await;
}
