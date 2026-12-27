#![cfg(feature = "test-util")]

use core::time::Duration;
use usb_core::mock::{self, MockBackend};
use usb_core::{
    DeviceFilter, Host, IsoInBuffer, IsoInStreamConfig, IsoMissedPolicy, IsoPacketStatus,
    descriptors::{Dir, TransferKind},
};

fn sample_host() -> Host<MockBackend> {
    let backend = MockBackend::new();
    let cfg = usb_core::descriptors::ConfigDescriptor {
        configuration_value: 1,
        attributes: 0x80,
        max_power_ma: 100,
        interfaces: vec![usb_core::descriptors::InterfaceDescriptor {
            number: 0,
            alt_setting: 0,
            class: 0xff,
            subclass: 0,
            protocol: 0,
            endpoints: vec![
                mock::ep(0x81, TransferKind::Isochronous, Dir::In, 64),
                mock::ep(0x01, TransferKind::Isochronous, Dir::Out, 64),
            ],
        }],
    };
    let dev = mock::MockDevice::new(0x1234, 0x5678, vec![cfg]);
    backend.add_device(dev);
    Host::from_backend(backend)
}

#[tokio::test]
async fn iso_in_buffer_layout() {
    let buf = IsoInBuffer::new(2, 8).unwrap();
    assert_eq!(buf.packets().len(), 2);
    assert_eq!(buf.data().len(), 16);
    assert_eq!(buf.packet_size(), 8);
}

#[tokio::test]
async fn iso_in_stream_ring_resubmits_and_reports_missed() {
    let host = sample_host();
    let dev = host
        .open(&DeviceFilter::vid_pid(0x1234, 0x5678))
        .await
        .unwrap();
    let active = dev.into_active().await.unwrap();
    let iface = active
        .claim_interface(0)
        .await
        .unwrap()
        .activate()
        .await
        .unwrap();
    let ep = iface.iso_in(0x81, 2).unwrap();
    let pipe = ep.mock_pipe();

    pipe.push_frame(vec![
        (IsoPacketStatus::Ok, vec![1, 2, 3, 4]),
        (IsoPacketStatus::Missed, vec![]),
    ]);
    pipe.push_frame(vec![
        (IsoPacketStatus::Ok, vec![9, 8]),
        (IsoPacketStatus::Ok, vec![7, 6]),
    ]);

    let mut cfg = IsoInStreamConfig::new(2);
    cfg.ring_depth = 1;
    cfg.timeout = Duration::from_millis(50);
    cfg.missed_policy = IsoMissedPolicy::Report;
    let mut stream = ep.start_stream(cfg).unwrap();

    let c1 = stream.next_completion().await.unwrap();
    let pkts: Vec<_> = c1.iter().map(|(d, s)| (s, d.to_vec())).collect();
    assert_eq!(pkts[0].0, IsoPacketStatus::Ok);
    assert_eq!(pkts[0].1, vec![1, 2, 3, 4]);
    assert_eq!(pkts[1].0, IsoPacketStatus::Missed);
    stream.recycle(c1.buffer);

    let c2 = stream.next_completion().await.unwrap();
    let pkts2: Vec<_> = c2.iter().map(|(d, s)| (s, d.to_vec())).collect();
    assert_eq!(pkts2[0].1, vec![9, 8]);
    assert_eq!(pkts2[1].1, vec![7, 6]);
}

#[tokio::test]
async fn iso_out_iter_uses_actual_len() {
    use usb_core::IsoOutBuffer;

    let mut buf = IsoOutBuffer::new(2, 4).unwrap();
    buf.data_mut()[..8].copy_from_slice(b"abcdefgh");
    for p in buf.packets_mut() {
        p.actual_len = 2;
        p.status = IsoPacketStatus::Ok;
    }
    let chunks: Vec<Vec<u8>> = buf
        .iter()
        .map(|(d, s)| {
            assert_eq!(s, IsoPacketStatus::Ok);
            d.to_vec()
        })
        .collect();
    assert_eq!(chunks, vec![b"ab".to_vec(), b"ef".to_vec()]);
}

#[tokio::test]
async fn iso_in_stream_fail_on_missed_policy() {
    let host = sample_host();
    let dev = host
        .open(&DeviceFilter::vid_pid(0x1234, 0x5678))
        .await
        .unwrap();
    let active = dev.into_active().await.unwrap();
    let iface = active
        .claim_interface(0)
        .await
        .unwrap()
        .activate()
        .await
        .unwrap();
    let ep = iface.iso_in(0x81, 1).unwrap();
    let pipe = ep.mock_pipe();
    pipe.push_frame(vec![(IsoPacketStatus::Missed, vec![])]);

    let mut cfg = IsoInStreamConfig::new(1);
    cfg.ring_depth = 1;
    cfg.timeout = Duration::from_millis(50);
    cfg.missed_policy = IsoMissedPolicy::FailStream;
    let mut stream = ep.start_stream(cfg).unwrap();
    let err = stream.next_completion().await.unwrap_err();
    match err {
        usb_core::UsbError::Protocol(msg) => assert!(msg.contains("missed")),
        other => panic!("unexpected: {other:?}"),
    }
}
