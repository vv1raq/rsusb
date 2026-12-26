//! Watch USB hotplug events.
//!
//! Run with: cargo run -p usb-core --example hotplug_watch --features backend-nusb

#[cfg(feature = "backend-nusb")]
#[tokio::main]
async fn main() -> usb_core::Result<()> {
    use usb_core::{DeviceFilter, Host};

    let host = Host::new()?;
    let mut watch = host.watch(vec![DeviceFilter::any()])?;
    println!("watching hotplug events...");
    loop {
        match usb_core::backend::HotplugWatch::next(&mut watch).await {
            Some(usb_core::HotplugEvent::Arrived(info)) => {
                println!("[+] {:04x}:{:04x} {:?}", info.vid, info.pid, info.product);
            }
            Some(usb_core::HotplugEvent::Left(id)) => {
                println!("[-] bus={} addr={}", id.bus, id.address);
            }
            Some(_) => {}
            None => break,
        }
    }
    Ok(())
}

#[cfg(not(feature = "backend-nusb"))]
fn main() {
    eprintln!("enable --features backend-nusb");
}
