use usb_core::backend::HotplugWatch;
use usb_core::mock::{ep, simple_device, MockBackend};
use usb_core::{DeviceFilter, Host, HotplugEvent};

#[tokio::test]
async fn hotplug_arrived_left_and_open_by_id() {
    let backend = MockBackend::new();
    let host = Host::from_backend(backend.clone());

    let mut watch = host.watch(vec![]).unwrap();

    let dev = simple_device(0x1234, 0x5678, vec![ep(0x81, usb_core::descriptors::TransferKind::Bulk, usb_core::descriptors::Dir::In, 64)]);
    let id = backend.add_device(dev);

    let ev = watch.next().await.unwrap();
    match ev {
        HotplugEvent::Arrived(info) => {
            assert_eq!(info.id, id);
            // open by id after hotplug
            let opened = host.open_id(&info.id).await.unwrap();
            assert_eq!(opened.info().vid, 0x1234);
        }
        other => panic!("expected Arrived, got {other:?}"),
    }

    backend.remove_device(&id);
    let ev = watch.next().await.unwrap();
    match ev {
        HotplugEvent::Left(left) => assert_eq!(left, id),
        other => panic!("expected Left, got {other:?}"),
    }
}

#[tokio::test]
async fn hotplug_filter_matches_only_selected_vid() {
    let backend = MockBackend::new();
    let host = Host::from_backend(backend.clone());
    let mut watch = host
        .watch(vec![DeviceFilter { vid: Some(0x9999), pid: None, serial: None, class: None }])
        .unwrap();

    let _id1 = backend.add_device(simple_device(0x1234, 0x0001, vec![]));
    let id2 = backend.add_device(simple_device(0x9999, 0x0002, vec![]));

    let ev = watch.next().await.unwrap();
    match ev {
        HotplugEvent::Arrived(info) => assert_eq!(info.id, id2),
        other => panic!("expected Arrived, got {other:?}"),
    }
}