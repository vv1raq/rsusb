#![cfg(feature = "test-util")]

use std::time::Duration;
use usb_core::mock::{self, MockBackend};
use usb_core::{
    DeviceFilter, Host,
    descriptors::{Dir, TransferKind},
    endpoint::{Bulk, In, Out},
};

fn sample_host() -> (Host<MockBackend>, usb_core::device::DeviceId) {
    let backend = MockBackend::new();
    let dev = mock::simple_device(
        0x1A86,
        0x7523,
        vec![
            mock::ep(0x82, TransferKind::Bulk, Dir::In, 64),
            mock::ep(0x02, TransferKind::Bulk, Dir::Out, 64),
        ],
    )
    .push_control_in_response(vec![0x12, 0x01, 0x00, 0x02]);
    let id = backend.add_device(dev);
    (Host::from_backend(backend), id)
}

#[tokio::test]
async fn typestate_open_claim_bulk_transfer() {
    let (host, _id) = sample_host();
    let dev = host
        .open(&DeviceFilter::vid_pid(0x1A86, 0x7523))
        .await
        .expect("open");

    // Control pipe is available in Open state.
    let ctrl = dev
        .control()
        .in_transfer(
            usb_core::ControlRequest::<usb_core::control::In>::new(
                usb_core::RequestType::Standard,
                usb_core::Recipient::Device,
                0x06,
            )
            .value(0x0100)
            .length(4),
        )
        .await
        .expect("control in");
    assert_eq!(ctrl[0], 0x12);

    let dev = dev.into_active().await.expect("active");
    let iface = dev
        .claim_interface(0)
        .await
        .expect("claim")
        .activate()
        .await
        .expect("activate");

    let ep_in = iface
        .endpoint::<Bulk, In>(usb_core::EndpointAddr::new(0x82))
        .expect("ep in");
    let ep_out = iface
        .endpoint::<Bulk, Out>(usb_core::EndpointAddr::new(0x02))
        .expect("ep out");

    // Feed mock IN data.
    ep_in.mock_pipe().push(b"hello".to_vec());

    let mut buf = [0u8; 64];
    let n = ep_in
        .read(&mut buf, Duration::from_millis(100))
        .await
        .expect("read");
    assert_eq!(&buf[..n], b"hello");

    let n = ep_out
        .write(b"ping", Duration::from_millis(100))
        .await
        .expect("write");
    assert_eq!(n, 4);
    assert_eq!(ep_out.mock_pipe().writes(), vec![b"ping".to_vec()]);
}

#[tokio::test]
async fn wrong_direction_is_rejected_at_runtime_by_descriptor_check() {
    let (host, _) = sample_host();
    let dev = host
        .open(&DeviceFilter::vid_pid(0x1A86, 0x7523))
        .await
        .unwrap();
    let dev = dev.into_active().await.unwrap();
    let iface = dev
        .claim_interface(0)
        .await
        .unwrap()
        .activate()
        .await
        .unwrap();

    // Asking for OUT on an IN address fails descriptor validation.
    let err = iface.endpoint::<Bulk, Out>(usb_core::EndpointAddr::new(0x82));
    assert!(matches!(err, Err(usb_core::UsbError::NoEndpoint { .. })));
}

#[tokio::test]
async fn hotplug_watch_reports_arrived_and_left() {
    let backend = MockBackend::new();
    let host = Host::from_backend(backend.clone());
    let mut watch = host.watch(vec![]).expect("watch");

    let dev = mock::simple_device(0x1234, 0x5678, vec![]);
    let id = backend.add_device(dev);

    let ev = usb_core::backend::HotplugWatch::next(&mut watch)
        .await
        .unwrap();
    match ev {
        usb_core::HotplugEvent::Arrived(info) => assert_eq!(info.id, id),
        other => panic!("expected Arrived, got {other:?}"),
    }

    backend.remove_device(&id);
    let ev = usb_core::backend::HotplugWatch::next(&mut watch)
        .await
        .unwrap();
    match ev {
        usb_core::HotplugEvent::Left(gone) => assert_eq!(gone, id),
        other => panic!("expected Left, got {other:?}"),
    }
}
