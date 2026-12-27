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

#[tokio::test]
async fn hotplug_filtered_watch_ignores_unmatched_left() {
    use usb_core::backend::HotplugWatch;
    use usb_core::HotplugEvent;

    let backend = MockBackend::new();
    let host = Host::from_backend(backend.clone());
    let mut watch = host
        .watch(vec![usb_core::DeviceFilter {
            vid: Some(0x1111),
            ..Default::default()
        }])
        .unwrap();

    let matched = backend.add_device(mock::simple_device(0x1111, 0x0001, vec![]));
    let unmatched = backend.add_device(mock::simple_device(0x2222, 0x0002, vec![]));

    match watch.next().await.unwrap() {
        HotplugEvent::Arrived(info) => assert_eq!(info.id, matched),
        other => panic!("expected matched Arrived, got {other:?}"),
    }

    backend.remove_device(&unmatched);
    assert!(
        tokio::time::timeout(Duration::from_millis(20), watch.next())
            .await
            .is_err(),
        "unmatched Left should be filtered out"
    );

    backend.remove_device(&matched);
    match watch.next().await.unwrap() {
        HotplugEvent::Left(id) => assert_eq!(id, matched),
        other => panic!("expected matched Left, got {other:?}"),
    }
}

#[tokio::test]
async fn mock_disconnect_wakes_pending_read() {
    let backend = MockBackend::new();
    let id = backend.add_device(mock::simple_device(
        0x1A86,
        0x7523,
        vec![mock::ep(0x82, TransferKind::Bulk, Dir::In, 64)],
    ));
    let host = Host::from_backend(backend.clone());
    let iface = host
        .open(&DeviceFilter::vid_pid(0x1A86, 0x7523))
        .await
        .unwrap()
        .into_active()
        .await
        .unwrap()
        .claim_interface(0)
        .await
        .unwrap()
        .activate()
        .await
        .unwrap();
    let ep = iface.bulk_in(0x82).unwrap();
    let mut buf = [0u8; 8];
    let (res, ()) = tokio::join!(
        ep.read(&mut buf, Duration::from_secs(5)),
        async {
            tokio::time::sleep(Duration::from_millis(10)).await;
            backend.remove_device(&id);
        }
    );
    assert!(matches!(res, Err(usb_core::UsbError::Disconnected)));
}

#[tokio::test]
async fn mock_timeout_and_cancel_are_not_sticky() {
    let (host, _id) = sample_host();
    let dev = host
        .open(&DeviceFilter::vid_pid(0x1A86, 0x7523))
        .await
        .unwrap()
        .into_active()
        .await
        .unwrap();
    let iface = dev
        .claim_interface(0)
        .await
        .unwrap()
        .activate()
        .await
        .unwrap();
    let ep_in = iface.bulk_in(0x82).unwrap();
    let mut buf = [0u8; 8];

    let err = ep_in
        .read(&mut buf, Duration::from_millis(10))
        .await
        .unwrap_err();
    assert!(matches!(err, usb_core::UsbError::Timeout(_)));

    let (res, ()) = tokio::join!(
        ep_in.read(&mut buf, Duration::from_secs(5)),
        async {
            tokio::time::sleep(Duration::from_millis(10)).await;
            ep_in.cancel();
        }
    );
    assert!(matches!(res, Err(usb_core::UsbError::Cancelled)));

    ep_in.mock_pipe().push(b"ok".to_vec());
    let n = ep_in
        .read(&mut buf, Duration::from_millis(100))
        .await
        .unwrap();
    assert_eq!(&buf[..n], b"ok");
}

#[tokio::test]
async fn control_out_rejects_oversized_payload_and_in_respects_length() {
    let (host, _id) = sample_host();
    let dev = host
        .open(&DeviceFilter::vid_pid(0x1A86, 0x7523))
        .await
        .unwrap();
    let ctrl = dev.control();

    let huge = vec![0u8; usize::from(u16::MAX) + 1];
    let req = usb_core::ControlRequest::<usb_core::control::Out>::new(
        usb_core::RequestType::Vendor,
        usb_core::Recipient::Device,
        0x01,
    );
    let err = ctrl.out_transfer(req, &huge).await.unwrap_err();
    assert!(matches!(err, usb_core::UsbError::Buffer(_)));

    let req = usb_core::ControlRequest::<usb_core::control::In>::new(
        usb_core::RequestType::Standard,
        usb_core::Recipient::Device,
        0x06,
    )
    .length(2);
    let data = ctrl.in_transfer(req).await.unwrap();
    assert_eq!(data, vec![0x12, 0x01]);
}

#[tokio::test]
async fn activate_alt_validates_and_updates_endpoints() {
    use usb_core::descriptors::{
        ConfigDescriptor, InterfaceDescriptor,
    };
    use usb_core::UsbError;

    let backend = MockBackend::new();
    let config = ConfigDescriptor {
        configuration_value: 1,
        attributes: 0x80,
        max_power_ma: 100,
        interfaces: vec![
            InterfaceDescriptor {
                number: 0,
                alt_setting: 0,
                class: 0xff,
                subclass: 0,
                protocol: 0,
                endpoints: vec![mock::ep(0x82, TransferKind::Bulk, Dir::In, 64)],
            },
            InterfaceDescriptor {
                number: 0,
                alt_setting: 1,
                class: 0xff,
                subclass: 0,
                protocol: 0,
                endpoints: vec![mock::ep(0x83, TransferKind::Bulk, Dir::In, 64)],
            },
        ],
    };
    backend.add_device(mock::MockDevice::new(0x1111, 0x2222, vec![config]));
    let host = Host::from_backend(backend);
    let dev = host
        .open(&DeviceFilter::vid_pid(0x1111, 0x2222))
        .await
        .unwrap()
        .into_active()
        .await
        .unwrap();

    let unclaimed = dev.claim_interface(0).await.unwrap();
    let err = match unclaimed.activate_alt(7).await {
        Ok(_) => panic!("invalid alt setting must fail"),
        Err(err) => err,
    };
    assert!(matches!(
        err,
        UsbError::NoInterface {
            iface: 0,
            alt: 7
        }
    ));

    let unclaimed = dev.claim_interface(0).await.unwrap();
    let iface = unclaimed.activate_alt(1).await.unwrap();
    assert_eq!(iface.descriptor().alt_setting, 1);
    assert!(iface.endpoint::<Bulk, In>(usb_core::EndpointAddr::new(0x82)).is_err());
    let ep = iface
        .endpoint::<Bulk, In>(usb_core::EndpointAddr::new(0x83))
        .unwrap();
    ep.mock_pipe().push(b"alt1".to_vec());
    let mut buf = [0u8; 8];
    let n = ep.read(&mut buf, Duration::from_secs(1)).await.unwrap();
    assert_eq!(&buf[..n], b"alt1");
}
