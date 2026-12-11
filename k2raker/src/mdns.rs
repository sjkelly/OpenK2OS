//! Minimal, zero-race pure-Rust RFC 6762 / RFC 6763 mDNS & DNS-SD responder
//! on UDP `224.0.0.251:5353` for `[zeroconf]`.
//!
//! All multicast group memberships (`IP_ADD_MEMBERSHIP` / `IP_DROP_MEMBERSHIP`)
//! across `eth0` / `wlan0` and all DNS query responses are serialized inside a
//! single `poll()` loop thread — eliminating the dual-NIC cold-boot race present
//! in `python-zeroconf` with zero locks and 0.0 forks/sec.

use std::ffi::CStr;
use std::fs;
use std::io;
use std::net::{Ipv4Addr, SocketAddrV4};
use std::os::fd::RawFd;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Mutex;
use std::thread::{self, JoinHandle};

use rustc_hash::FxHashSet;

use crate::{StopPipe, MOONRAKER_VERSION};

pub const MDNS_MULTICAST_IPV4: Ipv4Addr = Ipv4Addr::new(224, 0, 0, 251);
pub const MDNS_PORT: u16 = 5353;

pub const DNS_TYPE_A: u16 = 1;
pub const DNS_TYPE_PTR: u16 = 12;
pub const DNS_TYPE_TXT: u16 = 16;
pub const DNS_TYPE_SRV: u16 = 33;
pub const DNS_TYPE_ANY: u16 = 255;

pub const DNS_CLASS_IN: u16 = 1;
pub const DNS_CLASS_CACHE_FLUSH: u16 = 0x8000;
pub const DNS_QCLASS_QU_BIT: u16 = 0x8000;

pub const TTL_PTR_SECS: u32 = 4500;
pub const TTL_HOST_SECS: u32 = 120;

pub const SERVICE_TYPE_FQDN: &str = "_moonraker._tcp.local.";
pub const DNS_SD_SERVICES_FQDN: &str = "_services._dns-sd._udp.local.";

/// Normalize a hostname (e.g. from `/etc/hostname` or `moonraker.conf`) into a bare
/// DNS label without `.local` or whitespace, defaulting to `"k2plus"`.
pub fn normalize_hostname(raw: &str) -> String {
    let mut s = raw.trim();
    if let Some(stripped) = s.strip_suffix('.') {
        s = stripped;
    }
    if s.len() > ".local".len() && s[s.len() - 6..].eq_ignore_ascii_case(".local") {
        s = &s[..s.len() - 6];
    }
    if let Some((first_label, _)) = s.split_once('.') {
        s = first_label;
    }
    let cleaned: String = s
        .chars()
        .filter(|c| c.is_ascii_alphanumeric() || *c == '-' || *c == '_')
        .take(63)
        .collect();
    if cleaned.is_empty() {
        "k2plus".to_string()
    } else {
        cleaned
    }
}

/// Read `/etc/hostname`, defaulting to `"k2plus"`.
pub fn detect_hostname(configured: Option<&str>) -> String {
    if let Some(cfg) = configured {
        if !cfg.trim().is_empty() {
            return normalize_hostname(cfg);
        }
    }
    if let Ok(txt) = fs::read_to_string("/etc/hostname") {
        let h = normalize_hostname(&txt);
        if !h.is_empty() {
            return h;
        }
    }
    "k2plus".to_string()
}

/// Configuration for the mDNS responder.
#[derive(Debug, Clone)]
pub struct MdnsServiceConfig {
    pub hostname: String,
    pub port: u16,
    pub path: String,
    pub instance_uuid: Option<String>,
}

impl MdnsServiceConfig {
    pub fn new(hostname: Option<&str>, port: u16, instance_uuid: Option<&str>) -> Self {
        Self {
            hostname: detect_hostname(hostname),
            port,
            path: "/".to_string(),
            instance_uuid: instance_uuid.map(|s| s.to_string()),
        }
    }

    pub fn host_fqdn(&self) -> String {
        format!("{}.local.", self.hostname)
    }

    pub fn instance_fqdn(&self) -> String {
        format!("{}.{SERVICE_TYPE_FQDN}", self.hostname)
    }

    pub fn legacy_instance_fqdn(&self) -> String {
        format!("Moonraker @ {}.{SERVICE_TYPE_FQDN}", self.hostname)
    }

    pub fn txt_entries(&self) -> Vec<String> {
        let mut entries = vec![
            format!("path={}", self.path),
            format!("version={MOONRAKER_VERSION}"),
        ];
        if let Some(ref uid) = self.instance_uuid {
            if !uid.is_empty() {
                entries.push(format!("uuid={uid}"));
            }
        }
        entries
    }
}

/// Decoded DNS question entry.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DnsQuestion {
    pub name: String,
    pub qtype: u16,
    pub qclass: u16,
    pub unicast_response: bool,
}

/// Decode a DNS domain name starting at `start_offset` in `pkt`, handling RFC 1035
/// label compression pointers safely (strict jump limit + backward-pointer check).
///
/// Returns `(normalized_fqdn_with_trailing_dot, offset_immediately_after_name_in_pkt)`.
pub fn decode_dns_name(pkt: &[u8], start_offset: usize) -> Option<(String, usize)> {
    if start_offset >= pkt.len() {
        return None;
    }

    let mut labels: Vec<&str> = Vec::new();
    let mut total_chars = 0usize;
    let mut pos = start_offset;
    let mut end_offset: Option<usize> = None;
    let mut jumps = 0usize;

    loop {
        if pos >= pkt.len() {
            return None;
        }
        let len = pkt[pos];
        if len == 0 {
            let next_off = end_offset.unwrap_or(pos + 1);
            if labels.is_empty() {
                return Some((".".to_string(), next_off));
            }
            let mut out = labels.join(".");
            out.push('.');
            return Some((out, next_off));
        }

        if (len & 0xC0) == 0xC0 {
            if pos + 1 >= pkt.len() {
                return None;
            }
            if end_offset.is_none() {
                end_offset = Some(pos + 2);
            }
            let target = (((len & 0x3F) as usize) << 8) | (pkt[pos + 1] as usize);
            // Compression pointer must point strictly earlier in the packet.
            if target >= pos || target >= pkt.len() {
                return None;
            }
            jumps += 1;
            if jumps > 32 {
                return None;
            }
            pos = target;
            continue;
        }

        if (len & 0xC0) != 0 {
            // Reserved label bits
            return None;
        }

        let label_len = len as usize;
        if pos + 1 + label_len > pkt.len() {
            return None;
        }
        total_chars = total_chars.saturating_add(label_len + 1);
        if total_chars > 255 {
            return None;
        }
        let label_bytes = &pkt[pos + 1..pos + 1 + label_len];
        let label_str = std::str::from_utf8(label_bytes).ok()?;
        labels.push(label_str);
        pos += 1 + label_len;
    }
}

/// Encode a dot-separated domain name into uncompressed RFC 1035 wire labels.
pub fn encode_dns_name(buf: &mut Vec<u8>, fqdn: &str) -> Result<(), &'static str> {
    let trimmed = fqdn.trim_end_matches('.');
    if trimmed.is_empty() {
        buf.push(0);
        return Ok(());
    }
    for label in trimmed.split('.') {
        let bytes = label.as_bytes();
        if bytes.is_empty() || bytes.len() > 63 {
            return Err("invalid DNS label length");
        }
        buf.push(bytes.len() as u8);
        buf.extend_from_slice(bytes);
    }
    buf.push(0);
    Ok(())
}

#[derive(Debug, Clone, PartialEq, Eq)]
enum DnsRdata {
    A(Ipv4Addr),
    Ptr(String),
    Txt(Vec<String>),
    Srv {
        priority: u16,
        weight: u16,
        port: u16,
        target: String,
    },
}

#[derive(Debug, Clone, PartialEq, Eq)]
struct DnsRecord {
    name: String,
    rtype: u16,
    rclass: u16,
    ttl: u32,
    rdata: DnsRdata,
}

impl DnsRecord {
    fn encode(&self, out: &mut Vec<u8>) -> Result<(), &'static str> {
        encode_dns_name(out, &self.name)?;
        out.extend_from_slice(&self.rtype.to_be_bytes());
        out.extend_from_slice(&self.rclass.to_be_bytes());
        out.extend_from_slice(&self.ttl.to_be_bytes());

        let rdlen_pos = out.len();
        out.extend_from_slice(&0u16.to_be_bytes());
        let rdata_start = out.len();

        match &self.rdata {
            DnsRdata::A(ip) => {
                out.extend_from_slice(&ip.octets());
            }
            DnsRdata::Ptr(target) => {
                encode_dns_name(out, target)?;
            }
            DnsRdata::Txt(entries) => {
                if entries.is_empty() {
                    out.push(0);
                } else {
                    for entry in entries {
                        let b = entry.as_bytes();
                        let take = b.len().min(255);
                        out.push(take as u8);
                        out.extend_from_slice(&b[..take]);
                    }
                }
            }
            DnsRdata::Srv {
                priority,
                weight,
                port,
                target,
            } => {
                out.extend_from_slice(&priority.to_be_bytes());
                out.extend_from_slice(&weight.to_be_bytes());
                out.extend_from_slice(&port.to_be_bytes());
                encode_dns_name(out, target)?;
            }
        }

        let rdlen = out.len() - rdata_start;
        if rdlen > u16::MAX as usize {
            return Err("RDATA exceeds 65535 bytes");
        }
        let len_bytes = (rdlen as u16).to_be_bytes();
        out[rdlen_pos] = len_bytes[0];
        out[rdlen_pos + 1] = len_bytes[1];
        Ok(())
    }
}

fn push_unique_record(vec: &mut Vec<DnsRecord>, rec: DnsRecord) {
    if !vec.contains(&rec) {
        vec.push(rec);
    }
}

/// Parse an incoming DNS query packet into `(query_id, Vec<DnsQuestion>)`.
/// Returns `None` if the packet is a response (`QR == 1`), non-standard opcode, or malformed.
pub fn parse_dns_query(pkt: &[u8]) -> Option<(u16, Vec<DnsQuestion>)> {
    if pkt.len() < 12 {
        return None;
    }
    let id = u16::from_be_bytes([pkt[0], pkt[1]]);
    let flags = u16::from_be_bytes([pkt[2], pkt[3]]);
    // Ignore responses (QR == 1) and non-standard opcodes (OPCODE != 0).
    if (flags & 0x8000) != 0 || (flags & 0x7800) != 0 {
        return None;
    }
    let qdcount = u16::from_be_bytes([pkt[4], pkt[5]]) as usize;
    if qdcount == 0 || qdcount > 64 {
        return None;
    }

    let mut pos = 12usize;
    let mut questions = Vec::with_capacity(qdcount);
    for _ in 0..qdcount {
        let (name, next_pos) = decode_dns_name(pkt, pos)?;
        if next_pos + 4 > pkt.len() {
            return None;
        }
        let qtype = u16::from_be_bytes([pkt[next_pos], pkt[next_pos + 1]]);
        let raw_qclass = u16::from_be_bytes([pkt[next_pos + 2], pkt[next_pos + 3]]);
        let unicast_response = (raw_qclass & DNS_QCLASS_QU_BIT) != 0;
        let qclass = raw_qclass & !DNS_QCLASS_QU_BIT;
        questions.push(DnsQuestion {
            name,
            qtype,
            qclass,
            unicast_response,
        });
        pos = next_pos + 4;
    }
    Some((id, questions))
}

fn serialize_dns_response(
    id: u16,
    answers: &[DnsRecord],
    additionals: &[DnsRecord],
) -> Option<Vec<u8>> {
    if answers.is_empty() {
        return None;
    }
    let mut out = Vec::with_capacity(256);
    // Header: ID, Flags (QR=1, AA=1 -> 0x8400), QDCOUNT=0, ANCOUNT, NSCOUNT=0, ARCOUNT
    out.extend_from_slice(&id.to_be_bytes());
    out.extend_from_slice(&0x8400u16.to_be_bytes());
    out.extend_from_slice(&0u16.to_be_bytes());
    out.extend_from_slice(&(answers.len() as u16).to_be_bytes());
    out.extend_from_slice(&0u16.to_be_bytes());
    out.extend_from_slice(&(additionals.len() as u16).to_be_bytes());

    for rec in answers {
        rec.encode(&mut out).ok()?;
    }
    for rec in additionals {
        rec.encode(&mut out).ok()?;
    }
    Some(out)
}

/// Process a raw UDP mDNS packet and build a response if any question matches our service/host.
///
/// Returns `Some((wire_response_bytes, send_unicast_to_sender))` or `None`.
pub fn handle_mdns_packet(
    pkt: &[u8],
    src_port: u16,
    cfg: &MdnsServiceConfig,
    advertised_ips: &[Ipv4Addr],
) -> Option<(Vec<u8>, bool)> {
    if advertised_ips.is_empty() {
        return None;
    }
    let (query_id, questions) = parse_dns_query(pkt)?;

    let host_fqdn = cfg.host_fqdn();
    let instance_fqdn = cfg.instance_fqdn();
    let legacy_instance_fqdn = cfg.legacy_instance_fqdn();
    let txt_entries = cfg.txt_entries();

    let mut answers: Vec<DnsRecord> = Vec::new();
    let mut additionals: Vec<DnsRecord> = Vec::new();
    let mut all_qu = true;

    let make_srv = |owner: &str| DnsRecord {
        name: owner.to_string(),
        rtype: DNS_TYPE_SRV,
        rclass: DNS_CLASS_IN | DNS_CLASS_CACHE_FLUSH,
        ttl: TTL_HOST_SECS,
        rdata: DnsRdata::Srv {
            priority: 0,
            weight: 0,
            port: cfg.port,
            target: host_fqdn.clone(),
        },
    };
    let make_txt = |owner: &str| DnsRecord {
        name: owner.to_string(),
        rtype: DNS_TYPE_TXT,
        rclass: DNS_CLASS_IN | DNS_CLASS_CACHE_FLUSH,
        ttl: TTL_HOST_SECS,
        rdata: DnsRdata::Txt(txt_entries.clone()),
    };
    let make_a_records = |dst: &mut Vec<DnsRecord>| {
        for &ip in advertised_ips {
            push_unique_record(
                dst,
                DnsRecord {
                    name: host_fqdn.clone(),
                    rtype: DNS_TYPE_A,
                    rclass: DNS_CLASS_IN | DNS_CLASS_CACHE_FLUSH,
                    ttl: TTL_HOST_SECS,
                    rdata: DnsRdata::A(ip),
                },
            );
        }
    };

    for q in &questions {
        if q.qclass != DNS_CLASS_IN && q.qclass != DNS_TYPE_ANY {
            continue;
        }
        let mut matched = false;

        if q.name.eq_ignore_ascii_case(DNS_SD_SERVICES_FQDN)
            && (q.qtype == DNS_TYPE_PTR || q.qtype == DNS_TYPE_ANY)
        {
            push_unique_record(
                &mut answers,
                DnsRecord {
                    name: DNS_SD_SERVICES_FQDN.to_string(),
                    rtype: DNS_TYPE_PTR,
                    rclass: DNS_CLASS_IN,
                    ttl: TTL_PTR_SECS,
                    rdata: DnsRdata::Ptr(SERVICE_TYPE_FQDN.to_string()),
                },
            );
            matched = true;
        } else if q.name.eq_ignore_ascii_case(SERVICE_TYPE_FQDN)
            && (q.qtype == DNS_TYPE_PTR || q.qtype == DNS_TYPE_ANY)
        {
            push_unique_record(
                &mut answers,
                DnsRecord {
                    name: SERVICE_TYPE_FQDN.to_string(),
                    rtype: DNS_TYPE_PTR,
                    rclass: DNS_CLASS_IN,
                    ttl: TTL_PTR_SECS,
                    rdata: DnsRdata::Ptr(instance_fqdn.clone()),
                },
            );
            push_unique_record(&mut additionals, make_srv(&instance_fqdn));
            push_unique_record(&mut additionals, make_txt(&instance_fqdn));
            make_a_records(&mut additionals);
            matched = true;
        } else if q.name.eq_ignore_ascii_case(&instance_fqdn)
            || q.name.eq_ignore_ascii_case(&legacy_instance_fqdn)
        {
            let owner = if q.name.eq_ignore_ascii_case(&legacy_instance_fqdn) {
                &legacy_instance_fqdn
            } else {
                &instance_fqdn
            };
            if q.qtype == DNS_TYPE_SRV || q.qtype == DNS_TYPE_ANY {
                push_unique_record(&mut answers, make_srv(owner));
                make_a_records(&mut additionals);
                matched = true;
            }
            if q.qtype == DNS_TYPE_TXT || q.qtype == DNS_TYPE_ANY {
                push_unique_record(&mut answers, make_txt(owner));
                matched = true;
            }
        } else if q.name.eq_ignore_ascii_case(&host_fqdn)
            && (q.qtype == DNS_TYPE_A || q.qtype == DNS_TYPE_ANY)
        {
            make_a_records(&mut answers);
            matched = true;
        }

        if matched && !q.unicast_response {
            all_qu = false;
        }
    }

    if answers.is_empty() {
        return None;
    }

    // Remove any additional record already present in answers.
    additionals.retain(|rec| !answers.contains(rec));

    let legacy_unicast = src_port != MDNS_PORT;
    let resp_id = if legacy_unicast { query_id } else { 0 };
    let send_unicast = legacy_unicast || all_qu;
    let bytes = serialize_dns_response(resp_id, &answers, &additionals)?;
    Some((bytes, send_unicast))
}

/// Build an unsolicited mDNS announcement (or goodbye packet when `ttl == 0`).
pub fn build_mdns_announcement(
    cfg: &MdnsServiceConfig,
    advertised_ips: &[Ipv4Addr],
    ttl: u32,
) -> Option<Vec<u8>> {
    if advertised_ips.is_empty() {
        return None;
    }
    let host_fqdn = cfg.host_fqdn();
    let instance_fqdn = cfg.instance_fqdn();
    let ptr_ttl = if ttl == 0 { 0 } else { TTL_PTR_SECS };

    let mut answers = vec![
        DnsRecord {
            name: DNS_SD_SERVICES_FQDN.to_string(),
            rtype: DNS_TYPE_PTR,
            rclass: DNS_CLASS_IN,
            ttl: ptr_ttl,
            rdata: DnsRdata::Ptr(SERVICE_TYPE_FQDN.to_string()),
        },
        DnsRecord {
            name: SERVICE_TYPE_FQDN.to_string(),
            rtype: DNS_TYPE_PTR,
            rclass: DNS_CLASS_IN,
            ttl: ptr_ttl,
            rdata: DnsRdata::Ptr(instance_fqdn.clone()),
        },
        DnsRecord {
            name: instance_fqdn.clone(),
            rtype: DNS_TYPE_SRV,
            rclass: DNS_CLASS_IN | DNS_CLASS_CACHE_FLUSH,
            ttl,
            rdata: DnsRdata::Srv {
                priority: 0,
                weight: 0,
                port: cfg.port,
                target: host_fqdn.clone(),
            },
        },
        DnsRecord {
            name: instance_fqdn,
            rtype: DNS_TYPE_TXT,
            rclass: DNS_CLASS_IN | DNS_CLASS_CACHE_FLUSH,
            ttl,
            rdata: DnsRdata::Txt(cfg.txt_entries()),
        },
    ];

    for &ip in advertised_ips {
        push_unique_record(
            &mut answers,
            DnsRecord {
                name: host_fqdn.clone(),
                rtype: DNS_TYPE_A,
                rclass: DNS_CLASS_IN | DNS_CLASS_CACHE_FLUSH,
                ttl,
                rdata: DnsRdata::A(ip),
            },
        );
    }

    serialize_dns_response(0, &answers, &[])
}

/// Enumerate all active non-loopback IPv4 interface addresses via `libc::getifaddrs`.
pub fn active_non_loopback_ipv4s() -> Vec<Ipv4Addr> {
    let mut routable = Vec::new();
    let mut link_local = Vec::new();

    unsafe {
        let mut addrs: *mut libc::ifaddrs = std::ptr::null_mut();
        if libc::getifaddrs(&mut addrs) != 0 || addrs.is_null() {
            return Vec::new();
        }
        let mut cur = addrs;
        while !cur.is_null() {
            let ifa = &*cur;
            if !ifa.ifa_name.is_null() && !ifa.ifa_addr.is_null() {
                let flags = ifa.ifa_flags as libc::c_int;
                if (flags & libc::IFF_UP) != 0
                    && (flags & libc::IFF_LOOPBACK) == 0
                    && (*ifa.ifa_addr).sa_family as i32 == libc::AF_INET
                {
                    let _ifname = CStr::from_ptr(ifa.ifa_name as *const libc::c_char);
                    let sin = &*(ifa.ifa_addr as *const libc::sockaddr_in);
                    let ip = Ipv4Addr::from(sin.sin_addr.s_addr.to_ne_bytes());
                    if !ip.is_unspecified() && !ip.is_loopback() {
                        let oct = ip.octets();
                        if oct[0] == 169 && oct[1] == 254 {
                            if !link_local.contains(&ip) {
                                link_local.push(ip);
                            }
                        } else if !routable.contains(&ip) {
                            routable.push(ip);
                        }
                    }
                }
            }
            cur = ifa.ifa_next;
        }
        libc::freeifaddrs(addrs);
    }

    if !routable.is_empty() {
        routable
    } else {
        link_local
    }
}

fn open_mdns_socket() -> io::Result<RawFd> {
    let fd = unsafe {
        libc::socket(
            libc::AF_INET,
            libc::SOCK_DGRAM | libc::SOCK_NONBLOCK | libc::SOCK_CLOEXEC,
            libc::IPPROTO_UDP,
        )
    };
    if fd < 0 {
        return Err(io::Error::last_os_error());
    }

    let one: libc::c_int = 1;
    let ttl: libc::c_int = 255;
    unsafe {
        libc::setsockopt(
            fd,
            libc::SOL_SOCKET,
            libc::SO_REUSEADDR,
            &one as *const _ as *const libc::c_void,
            std::mem::size_of::<libc::c_int>() as libc::socklen_t,
        );
        libc::setsockopt(
            fd,
            libc::SOL_SOCKET,
            libc::SO_REUSEPORT,
            &one as *const _ as *const libc::c_void,
            std::mem::size_of::<libc::c_int>() as libc::socklen_t,
        );
        libc::setsockopt(
            fd,
            libc::IPPROTO_IP,
            libc::IP_MULTICAST_TTL,
            &ttl as *const _ as *const libc::c_void,
            std::mem::size_of::<libc::c_int>() as libc::socklen_t,
        );
        libc::setsockopt(
            fd,
            libc::IPPROTO_IP,
            libc::IP_MULTICAST_LOOP,
            &one as *const _ as *const libc::c_void,
            std::mem::size_of::<libc::c_int>() as libc::socklen_t,
        );

        let mut bind_addr: libc::sockaddr_in = std::mem::zeroed();
        bind_addr.sin_family = libc::AF_INET as libc::sa_family_t;
        bind_addr.sin_port = MDNS_PORT.to_be();
        bind_addr.sin_addr = libc::in_addr { s_addr: 0 };

        if libc::bind(
            fd,
            &bind_addr as *const libc::sockaddr_in as *const libc::sockaddr,
            std::mem::size_of::<libc::sockaddr_in>() as libc::socklen_t,
        ) != 0
        {
            let err = io::Error::last_os_error();
            libc::close(fd);
            return Err(err);
        }
    }

    Ok(fd)
}

fn make_ip_mreq(iface_ip: Ipv4Addr) -> libc::ip_mreq {
    libc::ip_mreq {
        imr_multiaddr: libc::in_addr {
            s_addr: u32::from_ne_bytes(MDNS_MULTICAST_IPV4.octets()),
        },
        imr_interface: libc::in_addr {
            s_addr: u32::from_ne_bytes(iface_ip.octets()),
        },
    }
}

fn sync_multicast_memberships(
    fd: RawFd,
    joined: &mut FxHashSet<Ipv4Addr>,
    current_ips: &[Ipv4Addr],
) -> bool {
    let want: FxHashSet<Ipv4Addr> = current_ips.iter().copied().collect();
    let mut changed = false;

    // Drop stale interface memberships (e.g. expired DHCP lease or unplugged cable).
    let to_drop: Vec<Ipv4Addr> = joined.difference(&want).copied().collect();
    for ip in to_drop {
        let mreq = make_ip_mreq(ip);
        unsafe {
            libc::setsockopt(
                fd,
                libc::IPPROTO_IP,
                libc::IP_DROP_MEMBERSHIP,
                &mreq as *const _ as *const libc::c_void,
                std::mem::size_of::<libc::ip_mreq>() as libc::socklen_t,
            );
        }
        joined.remove(&ip);
        changed = true;
    }

    // Add newly discovered non-loopback IPv4 interfaces.
    for &ip in current_ips {
        if joined.contains(&ip) {
            continue;
        }
        let mreq = make_ip_mreq(ip);
        let rc = unsafe {
            libc::setsockopt(
                fd,
                libc::IPPROTO_IP,
                libc::IP_ADD_MEMBERSHIP,
                &mreq as *const _ as *const libc::c_void,
                std::mem::size_of::<libc::ip_mreq>() as libc::socklen_t,
            )
        };
        if rc == 0 {
            joined.insert(ip);
            changed = true;
        }
    }

    // Also attempt default INADDR_ANY membership when no interface is up yet at cold boot.
    if joined.is_empty() {
        let any_mreq = make_ip_mreq(Ipv4Addr::UNSPECIFIED);
        unsafe {
            libc::setsockopt(
                fd,
                libc::IPPROTO_IP,
                libc::IP_ADD_MEMBERSHIP,
                &any_mreq as *const _ as *const libc::c_void,
                std::mem::size_of::<libc::ip_mreq>() as libc::socklen_t,
            );
        }
    }

    changed
}

fn send_udp_v4(fd: RawFd, payload: &[u8], dst: SocketAddrV4, via_ifaces: &[Ipv4Addr]) {
    let mut sin: libc::sockaddr_in = unsafe { std::mem::zeroed() };
    sin.sin_family = libc::AF_INET as libc::sa_family_t;
    sin.sin_port = dst.port().to_be();
    sin.sin_addr = libc::in_addr {
        s_addr: u32::from_ne_bytes(dst.ip().octets()),
    };

    if dst.ip().is_multicast() && !via_ifaces.is_empty() {
        for &iface_ip in via_ifaces {
            let in_if = libc::in_addr {
                s_addr: u32::from_ne_bytes(iface_ip.octets()),
            };
            unsafe {
                libc::setsockopt(
                    fd,
                    libc::IPPROTO_IP,
                    libc::IP_MULTICAST_IF,
                    &in_if as *const _ as *const libc::c_void,
                    std::mem::size_of::<libc::in_addr>() as libc::socklen_t,
                );
                libc::sendto(
                    fd,
                    payload.as_ptr() as *const libc::c_void,
                    payload.len(),
                    0,
                    &sin as *const libc::sockaddr_in as *const libc::sockaddr,
                    std::mem::size_of::<libc::sockaddr_in>() as libc::socklen_t,
                );
            }
        }
    } else {
        unsafe {
            libc::sendto(
                fd,
                payload.as_ptr() as *const libc::c_void,
                payload.len(),
                0,
                &sin as *const libc::sockaddr_in as *const libc::sockaddr,
                std::mem::size_of::<libc::sockaddr_in>() as libc::socklen_t,
            );
        }
    }
}

/// Running background mDNS / DNS-SD responder handle.
pub struct MdnsResponder {
    cfg: MdnsServiceConfig,
    stopped: AtomicBool,
    stop_pipe: StopPipe,
    refresh_pipe: StopPipe,
    worker: Mutex<Option<JoinHandle<()>>>,
}

impl MdnsResponder {
    /// Start the mDNS responder thread. If UDP multicast bind fails (e.g. in a restricted
    /// container/sandbox), logs a message once and continues gracefully.
    pub fn start(
        hostname: Option<&str>,
        port: u16,
        instance_uuid: Option<&str>,
    ) -> Self {
        Self::start_with_config(MdnsServiceConfig::new(hostname, port, instance_uuid))
    }

    pub fn start_with_config(cfg: MdnsServiceConfig) -> Self {
        let stop_pipe = StopPipe::new().expect("MdnsResponder StopPipe::new failed");
        let refresh_pipe = StopPipe::new().expect("MdnsResponder refresh StopPipe::new failed");

        let worker_handle = match open_mdns_socket() {
            Ok(sock_fd) => {
                let cfg_clone = cfg.clone();
                let stop_fd = stop_pipe.read_fd();
                let refresh_fd = refresh_pipe.read_fd();
                thread::Builder::new()
                    .name("k2raker-mdns".to_string())
                    .spawn(move || run_mdns_loop(sock_fd, stop_fd, refresh_fd, cfg_clone))
                    .ok()
            }
            Err(err) => {
                eprintln!(
                    "k2raker: mDNS UDP {}:{} bind skipped ({err}); continuing without mDNS",
                    MDNS_MULTICAST_IPV4, MDNS_PORT
                );
                None
            }
        };

        Self {
            cfg,
            stopped: AtomicBool::new(false),
            stop_pipe,
            refresh_pipe,
            worker: Mutex::new(worker_handle),
        }
    }

    pub fn config(&self) -> &MdnsServiceConfig {
        &self.cfg
    }

    /// Wake the mDNS thread to re-scan `getifaddrs` and refresh multicast memberships immediately.
    pub fn notify_network_changed(&self) {
        self.refresh_pipe.trigger();
    }

    pub fn stop(&self) {
        if !self.stopped.swap(true, Ordering::SeqCst) {
            self.stop_pipe.trigger();
        }
        if let Ok(mut slot) = self.worker.lock() {
            if let Some(handle) = slot.take() {
                if handle.thread().id() != thread::current().id() {
                    let _ = handle.join();
                }
            }
        }
    }
}

impl Drop for MdnsResponder {
    fn drop(&mut self) {
        self.stop();
    }
}

fn drain_pipe(fd: RawFd) {
    let mut scratch = [0u8; 64];
    loop {
        let n = unsafe { libc::read(fd, scratch.as_mut_ptr() as *mut libc::c_void, scratch.len()) };
        if n <= 0 {
            break;
        }
    }
}

fn run_mdns_loop(sock_fd: RawFd, stop_fd: RawFd, refresh_fd: RawFd, cfg: MdnsServiceConfig) {
    let mcast_dst = SocketAddrV4::new(MDNS_MULTICAST_IPV4, MDNS_PORT);
    let mut joined: FxHashSet<Ipv4Addr> = FxHashSet::default();
    let mut advertised_ips = active_non_loopback_ipv4s();
    if sync_multicast_memberships(sock_fd, &mut joined, &advertised_ips) {
        if let Some(pkt) = build_mdns_announcement(&cfg, &advertised_ips, TTL_HOST_SECS) {
            send_udp_v4(sock_fd, &pkt, mcast_dst, &advertised_ips);
        }
    }

    let mut recv_buf = [0u8; 2048];
    loop {
        let mut pfds = [
            libc::pollfd {
                fd: stop_fd,
                events: libc::POLLIN,
                revents: 0,
            },
            libc::pollfd {
                fd: refresh_fd,
                events: libc::POLLIN,
                revents: 0,
            },
            libc::pollfd {
                fd: sock_fd,
                events: libc::POLLIN,
                revents: 0,
            },
        ];

        let rc = unsafe { libc::poll(pfds.as_mut_ptr(), 3, 5000) };
        if rc < 0 {
            let err = io::Error::last_os_error();
            if err.raw_os_error() == Some(libc::EINTR) {
                continue;
            }
            break;
        }

        if (pfds[0].revents & (libc::POLLIN | libc::POLLHUP | libc::POLLERR)) != 0 {
            break;
        }

        let need_rescan = rc == 0 || (pfds[1].revents & libc::POLLIN) != 0;
        if (pfds[1].revents & libc::POLLIN) != 0 {
            drain_pipe(refresh_fd);
        }
        if need_rescan {
            let next_ips = active_non_loopback_ipv4s();
            let membership_changed = sync_multicast_memberships(sock_fd, &mut joined, &next_ips);
            if membership_changed || next_ips != advertised_ips {
                advertised_ips = next_ips;
                if let Some(pkt) = build_mdns_announcement(&cfg, &advertised_ips, TTL_HOST_SECS) {
                    send_udp_v4(sock_fd, &pkt, mcast_dst, &advertised_ips);
                }
            }
        }

        if (pfds[2].revents & libc::POLLIN) != 0 {
            loop {
                let mut src_sin: libc::sockaddr_in = unsafe { std::mem::zeroed() };
                let mut src_len = std::mem::size_of::<libc::sockaddr_in>() as libc::socklen_t;
                let n = unsafe {
                    libc::recvfrom(
                        sock_fd,
                        recv_buf.as_mut_ptr() as *mut libc::c_void,
                        recv_buf.len(),
                        0,
                        &mut src_sin as *mut libc::sockaddr_in as *mut libc::sockaddr,
                        &mut src_len,
                    )
                };
                if n <= 0 {
                    break;
                }
                let src_ip = Ipv4Addr::from(src_sin.sin_addr.s_addr.to_ne_bytes());
                let src_port = u16::from_be(src_sin.sin_port);
                if advertised_ips.is_empty() {
                    advertised_ips = active_non_loopback_ipv4s();
                    let _ = sync_multicast_memberships(sock_fd, &mut joined, &advertised_ips);
                }
                if let Some((resp, unicast)) =
                    handle_mdns_packet(&recv_buf[..n as usize], src_port, &cfg, &advertised_ips)
                {
                    if unicast {
                        send_udp_v4(
                            sock_fd,
                            &resp,
                            SocketAddrV4::new(src_ip, src_port),
                            &advertised_ips,
                        );
                    } else {
                        send_udp_v4(sock_fd, &resp, mcast_dst, &advertised_ips);
                    }
                }
            }
        }
    }

    // Best-effort RFC 6762 §10.1 goodbye packet (TTL = 0) on clean shutdown.
    if let Some(bye) = build_mdns_announcement(&cfg, &advertised_ips, 0) {
        send_udp_v4(sock_fd, &bye, mcast_dst, &advertised_ips);
    }

    unsafe {
        libc::close(sock_fd);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn build_query_packet(id: u16, questions: &[(&str, u16, u16)]) -> Vec<u8> {
        let mut pkt = Vec::new();
        pkt.extend_from_slice(&id.to_be_bytes());
        pkt.extend_from_slice(&0x0000u16.to_be_bytes()); // standard query
        pkt.extend_from_slice(&(questions.len() as u16).to_be_bytes());
        pkt.extend_from_slice(&0u16.to_be_bytes());
        pkt.extend_from_slice(&0u16.to_be_bytes());
        pkt.extend_from_slice(&0u16.to_be_bytes());
        for &(qname, qtype, qclass) in questions {
            encode_dns_name(&mut pkt, qname).unwrap();
            pkt.extend_from_slice(&qtype.to_be_bytes());
            pkt.extend_from_slice(&qclass.to_be_bytes());
        }
        pkt
    }

    fn decode_response_records(resp: &[u8]) -> (u16, u16, Vec<(String, u16, Vec<u8>)>) {
        assert!(resp.len() >= 12);
        let id = u16::from_be_bytes([resp[0], resp[1]]);
        let flags = u16::from_be_bytes([resp[2], resp[3]]);
        let qd = u16::from_be_bytes([resp[4], resp[5]]);
        let an = u16::from_be_bytes([resp[6], resp[7]]) as usize;
        let ns = u16::from_be_bytes([resp[8], resp[9]]) as usize;
        let ar = u16::from_be_bytes([resp[10], resp[11]]) as usize;
        assert_eq!(qd, 0);
        assert_eq!(ns, 0);

        let mut pos = 12usize;
        let mut recs = Vec::with_capacity(an + ar);
        for _ in 0..(an + ar) {
            let (name, next) = decode_dns_name(resp, pos).unwrap();
            let rtype = u16::from_be_bytes([resp[next], resp[next + 1]]);
            let rdlen = u16::from_be_bytes([resp[next + 8], resp[next + 9]]) as usize;
            let rdata = resp[next + 10..next + 10 + rdlen].to_vec();
            recs.push((name, rtype, rdata));
            pos = next + 10 + rdlen;
        }
        assert_eq!(pos, resp.len());
        (id, flags, recs)
    }

    #[test]
    fn test_dns_name_compression_and_cycle_rejection() {
        // Build packet with `_moonraker._tcp.local.` at offset 12, then a compressed name
        // `k2plus.<ptr to offset 12>` after it.
        let mut pkt = vec![0u8; 12];
        encode_dns_name(&mut pkt, "_moonraker._tcp.local.").unwrap();
        let comp_start = pkt.len();
        pkt.push(6);
        pkt.extend_from_slice(b"k2plus");
        pkt.push(0xC0);
        pkt.push(12);
        pkt.extend_from_slice(&[0x00, 0x21]); // trailing bytes

        let (decoded, after) = decode_dns_name(&pkt, comp_start).unwrap();
        assert_eq!(decoded, "k2plus._moonraker._tcp.local.");
        assert_eq!(after, comp_start + 1 + 6 + 2);

        // Self-referential pointer loop at offset 12 (`0xC0 0x0C`) must return None immediately!
        let mut malicious = vec![0u8; 12];
        malicious.extend_from_slice(&[0xC0, 0x0C, 0x00, 0x01, 0x00, 0x01]);
        assert!(decode_dns_name(&malicious, 12).is_none());
    }

    #[test]
    fn test_mdns_ptr_srv_txt_and_a_queries() {
        let cfg = MdnsServiceConfig::new(Some("k2plus.local\n"), 7126, Some("12345678"));
        assert_eq!(cfg.hostname, "k2plus");
        let ips = [Ipv4Addr::new(192, 168, 1, 146), Ipv4Addr::new(10, 0, 0, 42)];

        // 1. PTR _services._dns-sd._udp.local. from port 5353 -> multicast response (id=0)
        let q_sd = build_query_packet(0x4242, &[(DNS_SD_SERVICES_FQDN, DNS_TYPE_PTR, DNS_CLASS_IN)]);
        let (resp_sd, unicast_sd) = handle_mdns_packet(&q_sd, 5353, &cfg, &ips).unwrap();
        assert!(!unicast_sd);
        let (id_sd, flags_sd, recs_sd) = decode_response_records(&resp_sd);
        assert_eq!(id_sd, 0);
        assert_eq!(flags_sd, 0x8400);
        assert_eq!(recs_sd.len(), 1);
        assert_eq!(recs_sd[0].0, DNS_SD_SERVICES_FQDN);
        assert_eq!(recs_sd[0].1, DNS_TYPE_PTR);
        assert_eq!(
            decode_dns_name(&recs_sd[0].2, 0).unwrap().0,
            SERVICE_TYPE_FQDN
        );

        // 2. PTR _moonraker._tcp.local. -> PTR answer + SRV, TXT, and 2x A additionals
        let q_ptr = build_query_packet(0x1111, &[(SERVICE_TYPE_FQDN, DNS_TYPE_PTR, DNS_CLASS_IN)]);
        let (resp_ptr, unicast_ptr) = handle_mdns_packet(&q_ptr, 5353, &cfg, &ips).unwrap();
        assert!(!unicast_ptr);
        let (_, _, recs_ptr) = decode_response_records(&resp_ptr);
        assert_eq!(recs_ptr.len(), 5); // 1 PTR + 1 SRV + 1 TXT + 2 A
        assert!(recs_ptr
            .iter()
            .any(|(n, t, _)| n == SERVICE_TYPE_FQDN && *t == DNS_TYPE_PTR));
        let srv = recs_ptr
            .iter()
            .find(|(n, t, _)| n == "k2plus._moonraker._tcp.local." && *t == DNS_TYPE_SRV)
            .unwrap();
        assert_eq!(u16::from_be_bytes([srv.2[4], srv.2[5]]), 7126);
        assert_eq!(decode_dns_name(&srv.2, 6).unwrap().0, "k2plus.local.");

        let txt = recs_ptr
            .iter()
            .find(|(n, t, _)| n == "k2plus._moonraker._tcp.local." && *t == DNS_TYPE_TXT)
            .unwrap();
        // First TXT string must be `path=/` (len 6 + b"path=/")
        assert_eq!(txt.2[0], 6);
        assert_eq!(&txt.2[1..7], b"path=/");

        // 3. Direct A query for `K2PLUS.local.` (case-insensitive) from legacy port 54321 -> unicast with echoed ID
        let q_a = build_query_packet(0xBEEF, &[("K2PLUS.local.", DNS_TYPE_A, DNS_CLASS_IN)]);
        let (resp_a, unicast_a) = handle_mdns_packet(&q_a, 54321, &cfg, &ips).unwrap();
        assert!(unicast_a);
        let (id_a, _, recs_a) = decode_response_records(&resp_a);
        assert_eq!(id_a, 0xBEEF);
        assert_eq!(recs_a.len(), 2);
        assert_eq!(recs_a[0].2, vec![192, 168, 1, 146]);
        assert_eq!(recs_a[1].2, vec![10, 0, 0, 42]);

        // 4. Multi-question SRV + TXT with QU bit set on port 5353 -> unicast response
        let q_multi = build_query_packet(
            0x2222,
            &[
                (
                    "k2plus._moonraker._tcp.local.",
                    DNS_TYPE_SRV,
                    DNS_CLASS_IN | DNS_QCLASS_QU_BIT,
                ),
                (
                    "k2plus._moonraker._tcp.local.",
                    DNS_TYPE_TXT,
                    DNS_CLASS_IN | DNS_QCLASS_QU_BIT,
                ),
            ],
        );
        let (resp_m, unicast_m) = handle_mdns_packet(&q_multi, 5353, &cfg, &ips).unwrap();
        assert!(unicast_m);
        let (_, _, recs_m) = decode_response_records(&resp_m);
        assert_eq!(recs_m.len(), 4); // SRV + TXT + 2x A

        // 5. DNS response packets (QR=1) and unrelated domains must be ignored
        assert!(handle_mdns_packet(&resp_ptr, 5353, &cfg, &ips).is_none());
        let q_other = build_query_packet(1, &[("otherprinter.local.", DNS_TYPE_A, DNS_CLASS_IN)]);
        assert!(handle_mdns_packet(&q_other, 5353, &cfg, &ips).is_none());
    }
}
