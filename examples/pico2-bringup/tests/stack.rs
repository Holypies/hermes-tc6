//! A full smoltcp stack on each chip (#14): ARP, ICMP echo, UDP and TCP between the two
//! LAN8651s, with the drivers run only from the IRQ_N interrupt (`pico2_bringup::irq_driven`).
//! Wiring: see `src/lib.rs`. Run with `cargo test --test stack`.
//!
//! Both `Interface`s run on the one Pico: thread mode polls A's and B's stacks in turn, and the
//! interrupt handler services both chips. A is 192.168.69.1, B is 192.168.69.2.
//!
//! The TCP transfers move many times the 8 KiB ring size in both directions (data one way, ACKs
//! the other), so every receive and transmit ring wraps repeatedly.

#![no_std]
#![no_main]

use defmt_rtt as _;
use rp235x_hal::pac::interrupt;

#[interrupt]
fn IO_IRQ_BANK0() {
    pico2_bringup::irq_driven::on_io_irq();
}

#[embedded_test::setup]
fn setup() {
    // SAFETY: first code after reset, single core.
    unsafe { pico2_bringup::early_init() };
}

#[cfg(test)]
#[embedded_test::tests]
mod tests {
    use defmt::{assert, assert_eq, info, warn};
    use pico2_bringup::irq_driven::{self, Link, STATS_A, STATS_B, Stats, forward_kicks, report};
    use pico2_bringup::test_frame::{MAC_A, MAC_B};
    use pico2_bringup::{Lo, SPI_HZ, Timer};
    use smoltcp::iface::{Config, Interface, SocketSet, SocketStorage};
    use smoltcp::phy::ChecksumCapabilities;
    use smoltcp::socket::{icmp, tcp, udp};
    use smoltcp::storage::PacketMetadata;
    use smoltcp::time::Instant;
    use smoltcp::wire::{
        EthernetAddress, HardwareAddress, Icmpv4Packet, Icmpv4Repr, IpAddress, IpCidr,
    };

    const IP_A: IpAddress = IpAddress::v4(192, 168, 69, 1);
    const IP_B: IpAddress = IpAddress::v4(192, 168, 69, 2);
    /// Largest UDP payload in one 1514-byte frame: 1500 - 20 (IPv4) - 8 (UDP).
    const MAX_UDP: usize = 1472;

    #[init]
    fn init() -> Link {
        irq_driven::start(SPI_HZ)
    }

    fn now(timer: &Timer) -> Instant {
        Instant::from_micros(timer.get_counter().ticks() as i64)
    }

    fn iface(lo: &mut Lo, mac: [u8; 6], ip: IpAddress, timer: &Timer) -> Interface {
        let mut config = Config::new(HardwareAddress::Ethernet(EthernetAddress(mac)));
        config.random_seed = u64::from(mac[5]);
        let mut iface = Interface::new(config, lo, now(timer));
        iface.update_ip_addrs(|addrs| addrs.push(IpCidr::new(ip, 24)).unwrap());
        iface
    }

    /// One pass of thread mode: poll both stacks, then hand any service signals to the handler.
    fn poll(
        l: &mut Link,
        ia: &mut Interface,
        sa: &mut SocketSet<'_>,
        ib: &mut Interface,
        sb: &mut SocketSet<'_>,
    ) {
        let t = now(&l.timer);
        let _ = ia.poll(t, &mut l.lo_a, sa);
        let _ = ib.poll(t, &mut l.lo_b, sb);
        forward_kicks();
    }

    /// Log the handler statistics and chip status, and fail on driver errors.
    fn finish() {
        let (s0_a, s0_b) = report();
        assert_eq!(Stats::get(&STATS_A.errors), 0, "A driver errors");
        assert_eq!(Stats::get(&STATS_B.errors), 0, "B driver errors");
        for (name, s0) in [("A", s0_a), ("B", s0_b)] {
            if s0.is_some_and(|v| v != 0) {
                warn!("{=str}: STATUS0 not clean at the end: {=?}", name, s0);
            }
        }
    }

    /// ARP, then `COUNT` ICMP echo requests from A, each answered by B's stack. The first
    /// request also waits for ARP to resolve.
    #[test]
    #[timeout(20)]
    fn ping_a_to_b(mut l: Link) {
        const COUNT: u16 = 10;
        const IDENT: u16 = 0x2207;
        const DATA: [u8; 56] = {
            let mut d = [0u8; 56];
            let mut i = 0;
            while i < 56 {
                d[i] = i as u8;
                i += 1;
            }
            d
        };
        let checksums = ChecksumCapabilities::default();

        let mut ia = iface(&mut l.lo_a, MAC_A, IP_A, &l.timer);
        let mut ib = iface(&mut l.lo_b, MAC_B, IP_B, &l.timer);
        let mut rx_meta = [PacketMetadata::EMPTY; 4];
        let mut rx_data = [0u8; 512];
        let mut tx_meta = [PacketMetadata::EMPTY; 4];
        let mut tx_data = [0u8; 512];
        let mut socket = icmp::Socket::new(
            icmp::PacketBuffer::new(&mut rx_meta[..], &mut rx_data[..]),
            icmp::PacketBuffer::new(&mut tx_meta[..], &mut tx_data[..]),
        );
        socket.bind(icmp::Endpoint::Ident(IDENT)).unwrap();
        let mut storage_a = [SocketStorage::EMPTY; 1];
        let mut storage_b = [SocketStorage::EMPTY; 1];
        let mut sa = SocketSet::new(&mut storage_a[..]);
        let mut sb = SocketSet::new(&mut storage_b[..]);
        let h = sa.add(socket);

        let mut replies = 0u16;
        for seq in 0..COUNT {
            let sent_at = now(&l.timer);
            {
                let socket = sa.get_mut::<icmp::Socket>(h);
                let repr = Icmpv4Repr::EchoRequest {
                    ident: IDENT,
                    seq_no: seq,
                    data: &DATA,
                };
                let buf = socket.send(repr.buffer_len(), IP_B).unwrap();
                repr.emit(&mut Icmpv4Packet::new_unchecked(buf), &checksums);
            }
            let mut answered = false;
            while !answered && (now(&l.timer) - sent_at).total_millis() < 1000 {
                poll(&mut l, &mut ia, &mut sa, &mut ib, &mut sb);
                let socket = sa.get_mut::<icmp::Socket>(h);
                while let Ok((payload, from)) = socket.recv() {
                    let packet = Icmpv4Packet::new_checked(payload).unwrap();
                    if let Ok(Icmpv4Repr::EchoReply {
                        ident,
                        seq_no,
                        data,
                    }) = Icmpv4Repr::parse(&packet, &checksums)
                        && ident == IDENT
                        && seq_no == seq
                        && from == IP_B
                    {
                        assert_eq!(data, &DATA[..], "echo data corrupted");
                        let rtt = (now(&l.timer) - sent_at).total_micros();
                        info!("reply seq={=u16} rtt={=u64} us", seq, rtt);
                        answered = true;
                    }
                }
            }
            if answered {
                replies += 1;
            } else {
                warn!("no reply to seq {=u16}", seq);
            }
        }
        finish();
        assert_eq!(replies, COUNT, "lost echo replies");
    }

    /// UDP payload for datagram `i`: its size cycles from 1 byte up to a full frame.
    fn udp_len(i: usize) -> usize {
        const LENS: [usize; 7] = [1, 18, 64, 100, 512, 1000, MAX_UDP];
        LENS[i % LENS.len()]
    }

    fn udp_byte(i: usize, k: usize) -> u8 {
        (k as u8).wrapping_mul(13).wrapping_add(i as u8)
    }

    /// A sends datagrams to B's echo port one at a time; B's application echoes each back; A
    /// checks every echo. Sizes go up to a full 1514-byte frame.
    #[test]
    #[timeout(30)]
    fn udp_echo_a_to_b(mut l: Link) {
        const COUNT: usize = 49;
        const PORT: u16 = 7;

        let mut ia = iface(&mut l.lo_a, MAC_A, IP_A, &l.timer);
        let mut ib = iface(&mut l.lo_b, MAC_B, IP_B, &l.timer);
        let (mut a_rm, mut a_rd, mut a_tm, mut a_td) = (
            [PacketMetadata::EMPTY; 4],
            [0u8; 2 * MAX_UDP],
            [PacketMetadata::EMPTY; 4],
            [0u8; 2 * MAX_UDP],
        );
        let (mut b_rm, mut b_rd, mut b_tm, mut b_td) = (
            [PacketMetadata::EMPTY; 4],
            [0u8; 2 * MAX_UDP],
            [PacketMetadata::EMPTY; 4],
            [0u8; 2 * MAX_UDP],
        );
        let mut a_sock = udp::Socket::new(
            udp::PacketBuffer::new(&mut a_rm[..], &mut a_rd[..]),
            udp::PacketBuffer::new(&mut a_tm[..], &mut a_td[..]),
        );
        let mut b_sock = udp::Socket::new(
            udp::PacketBuffer::new(&mut b_rm[..], &mut b_rd[..]),
            udp::PacketBuffer::new(&mut b_tm[..], &mut b_td[..]),
        );
        a_sock.bind(5007).unwrap();
        b_sock.bind(PORT).unwrap();
        let mut storage_a = [SocketStorage::EMPTY; 1];
        let mut storage_b = [SocketStorage::EMPTY; 1];
        let mut sa = SocketSet::new(&mut storage_a[..]);
        let mut sb = SocketSet::new(&mut storage_b[..]);
        let ha = sa.add(a_sock);
        let hb = sb.add(b_sock);

        let mut out = [0u8; MAX_UDP];
        let mut back = [0u8; MAX_UDP];
        let mut echoed = 0usize;
        for i in 0..COUNT {
            let len = udp_len(i);
            for (k, b) in out[..len].iter_mut().enumerate() {
                *b = udp_byte(i, k);
            }
            sa.get_mut::<udp::Socket>(ha)
                .send_slice(&out[..len], (IP_B, PORT))
                .unwrap();
            let sent_at = now(&l.timer);
            let mut done = false;
            while !done && (now(&l.timer) - sent_at).total_millis() < 1000 {
                poll(&mut l, &mut ia, &mut sa, &mut ib, &mut sb);
                // B: echo whatever arrives.
                let b = sb.get_mut::<udp::Socket>(hb);
                while let Ok((n, meta)) = b.recv_slice(&mut back) {
                    b.send_slice(&back[..n], meta.endpoint).unwrap();
                }
                // A: check the echo.
                if let Ok((n, _)) = sa.get_mut::<udp::Socket>(ha).recv_slice(&mut back) {
                    assert_eq!(n, len, "echo length");
                    assert!(back[..n] == out[..len], "echo contents");
                    done = true;
                }
            }
            if done {
                echoed += 1;
            } else {
                warn!("datagram {=usize} ({=usize} bytes) not echoed", i, len);
            }
        }
        info!("{=usize}/{=usize} datagrams echoed", echoed, COUNT);
        finish();
        assert_eq!(echoed, COUNT, "lost datagrams");
    }

    /// Byte `k` of the TCP stream: period 251 (prime), so it never lines up with chunk, frame
    /// or ring boundaries and a dropped, repeated or reordered segment shows up.
    fn stream_byte(k: usize) -> u8 {
        (k % 251) as u8
    }

    /// Push `total` bytes over TCP from one chip to the other and check every byte. `a_sends`
    /// picks the direction. Returns the transfer time in ms.
    fn tcp_bulk(l: &mut Link, total: usize, a_sends: bool, timeout_ms: u64) -> u64 {
        const PORT: u16 = 5000;
        let mut ia = iface(&mut l.lo_a, MAC_A, IP_A, &l.timer);
        let mut ib = iface(&mut l.lo_b, MAC_B, IP_B, &l.timer);
        let (mut a_rx, mut a_tx) = ([0u8; 8192], [0u8; 8192]);
        let (mut b_rx, mut b_tx) = ([0u8; 8192], [0u8; 8192]);
        let a_sock = tcp::Socket::new(
            tcp::SocketBuffer::new(&mut a_rx[..]),
            tcp::SocketBuffer::new(&mut a_tx[..]),
        );
        let mut b_sock = tcp::Socket::new(
            tcp::SocketBuffer::new(&mut b_rx[..]),
            tcp::SocketBuffer::new(&mut b_tx[..]),
        );
        b_sock.listen(PORT).unwrap();
        let mut storage_a = [SocketStorage::EMPTY; 1];
        let mut storage_b = [SocketStorage::EMPTY; 1];
        let mut sa = SocketSet::new(&mut storage_a[..]);
        let mut sb = SocketSet::new(&mut storage_b[..]);
        let ha = sa.add(a_sock);
        let hb = sb.add(b_sock);
        sa.get_mut::<tcp::Socket>(ha)
            .connect(ia.context(), (IP_B, PORT), 49152)
            .unwrap();

        let start = now(&l.timer);
        let (mut sent, mut received) = (0usize, 0usize);
        let mut chunk = [0u8; 1024];
        while received < total {
            let elapsed = (now(&l.timer) - start).total_millis();
            assert!(
                elapsed < timeout_ms,
                "TCP transfer stalled at {=usize}/{=usize} bytes",
                received,
                total
            );
            poll(l, &mut ia, &mut sa, &mut ib, &mut sb);

            let (tx, rx) = if a_sends {
                (sa.get_mut::<tcp::Socket>(ha), sb.get_mut::<tcp::Socket>(hb))
            } else {
                (sb.get_mut::<tcp::Socket>(hb), sa.get_mut::<tcp::Socket>(ha))
            };
            if tx.may_send() && sent < total {
                let n = chunk.len().min(total - sent);
                for (k, b) in chunk[..n].iter_mut().enumerate() {
                    *b = stream_byte(sent + k);
                }
                sent += tx.send_slice(&chunk[..n]).unwrap();
            }
            while rx.can_recv() {
                let n = rx.recv_slice(&mut chunk).unwrap();
                for (k, &b) in chunk[..n].iter().enumerate() {
                    if b != stream_byte(received + k) {
                        defmt::panic!(
                            "stream byte {=usize}: got {=u8}, want {=u8}",
                            received + k,
                            b,
                            stream_byte(received + k)
                        );
                    }
                }
                received += n;
            }
        }
        let ms = (now(&l.timer) - start).total_millis();
        info!(
            "TCP: {=usize} bytes in {=u64} ms ({=u64} kB/s), each 8 KiB ring cycled ~{=usize} times",
            total,
            ms,
            total as u64 / ms.max(1),
            total / 8192
        );
        ms
    }

    /// 64 KiB A -> B at the default 1 MHz SPI clock.
    #[test]
    #[timeout(60)]
    fn tcp_bulk_a_to_b(mut l: Link) {
        tcp_bulk(&mut l, 64 * 1024, true, 50_000);
        finish();
    }

    /// 256 KiB B -> A with both SPI buses at 12 MHz, so the chips are serviced faster than the
    /// 10 Mbit/s line.
    #[test]
    #[timeout(60)]
    fn tcp_bulk_b_to_a_12mhz(mut l: Link) {
        irq_driven::set_spi(12_000_000);
        tcp_bulk(&mut l, 256 * 1024, false, 50_000);
        finish();
    }
}
