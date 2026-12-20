//! Pure-Rust direct `wpa_supplicant` UNIX `SOCK_DGRAM` Wi-Fi control client,
//! response parsers, and deterministic [`SimWifi`] mock.
//!
//! Zero `wpa_cli` subprocess forks. Binds an ephemeral local socket inside
//! `/run/wpa_supplicant/client` (cleaned up on `Drop`) matching `os/init`.

use std::collections::HashMap;
use std::fs;
use std::io::{self, ErrorKind};
use std::os::unix::net::UnixDatagram;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};
use std::time::Duration;

use serde::{Deserialize, Serialize};

pub const DEFAULT_WPA_CTRL_SOCK: &str = "/etc/wifi/wpa_supplicant/sockets/wlan0";
pub const DEFAULT_WPA_CLIENT_DIR: &str = "/run/wpa_supplicant/client";

static CLIENT_SEQ: AtomicU64 = AtomicU64::new(1);

#[derive(Debug, Clone, PartialEq, Eq, Default, Serialize, Deserialize)]
pub struct WifiStatus {
    pub state: String,
    pub ssid: String,
    pub bssid: String,
    pub ip_address: String,
    pub freq_mhz: u32,
    pub signal_dbm: Option<i32>,
}

#[derive(Debug, Clone, PartialEq, Eq, Default, Serialize, Deserialize)]
pub struct WifiNetwork {
    pub ssid: String,
    pub bssid: String,
    pub freq_mhz: u32,
    pub rssi_dbm: i32,
    pub signal_bars: u8,
    pub flags: String,
    pub is_secured: bool,
}

#[derive(Debug, Clone, PartialEq, Eq, Default, Serialize, Deserialize)]
pub struct SavedNetwork {
    pub id: u32,
    pub ssid: String,
    pub bssid: String,
    pub flags: String,
}

pub trait WifiControl {
    fn status(&self) -> io::Result<WifiStatus>;
    fn scan(&self) -> io::Result<Vec<WifiNetwork>>;
    fn connect(&mut self, ssid: &str, psk: Option<&str>) -> io::Result<()>;
    fn disconnect(&mut self) -> io::Result<()>;
    fn forget(&mut self, id: u32) -> io::Result<()>;
}

/// Direct UNIX datagram client talking to `wpa_supplicant`'s control socket.
pub struct WpaSupplicantClient {
    sock: UnixDatagram,
    local_sock_path: PathBuf,
}

impl WpaSupplicantClient {
    pub fn connect(ctrl_sock: impl AsRef<Path>, client_dir: impl AsRef<Path>) -> io::Result<Self> {
        let ctrl_path = ctrl_sock.as_ref();
        let dir = client_dir.as_ref();
        fs::create_dir_all(dir)?;

        let seq = CLIENT_SEQ.fetch_add(1, Ordering::Relaxed);
        let local_sock_path = dir.join(format!("k2screen-{}-{seq}.sock", std::process::id()));
        match fs::remove_file(&local_sock_path) {
            Ok(()) => {}
            Err(e) if e.kind() == ErrorKind::NotFound => {}
            Err(e) => return Err(e),
        }

        let sock = UnixDatagram::bind(&local_sock_path)?;
        let timeout = Some(Duration::from_secs(2));
        sock.set_read_timeout(timeout)?;
        sock.set_write_timeout(timeout)?;
        if let Err(e) = sock.connect(ctrl_path) {
            drop(sock);
            let _ = fs::remove_file(&local_sock_path);
            return Err(e);
        }

        Ok(Self {
            sock,
            local_sock_path,
        })
    }

    pub fn local_socket_path(&self) -> &Path {
        &self.local_sock_path
    }

    pub fn command(&self, cmd: &str) -> io::Result<String> {
        self.sock.send(cmd.as_bytes())?;
        let mut buf = vec![0u8; 8192];
        for _ in 0..32 {
            let n = self.sock.recv(&mut buf)?;
            let reply = String::from_utf8_lossy(&buf[..n]).into_owned();
            // Skip unsolicited monitor events like `<3>CTRL-EVENT-SCAN-STARTED`
            if reply.starts_with('<') {
                if let Some(gt) = reply.find('>') {
                    if reply[1..gt].chars().all(|c| c.is_ascii_digit()) {
                        continue;
                    }
                }
            }
            return Ok(reply);
        }
        Err(io::Error::new(
            ErrorKind::TimedOut,
            "too many unsolicited wpa_supplicant events without reply",
        ))
    }
}

impl Drop for WpaSupplicantClient {
    fn drop(&mut self) {
        let _ = fs::remove_file(&self.local_sock_path);
    }
}

impl WifiControl for WpaSupplicantClient {
    fn status(&self) -> io::Result<WifiStatus> {
        let raw = self.command("STATUS")?;
        let mut st = parse_status(&raw);
        if st.state == "COMPLETED" {
            if let Ok(sig_raw) = self.command("SIGNAL_POLL") {
                for line in sig_raw.lines() {
                    if let Some((k, v)) = line.split_once('=') {
                        if k.trim() == "RSSI" {
                            if let Ok(dbm) = v.trim().parse::<i32>() {
                                st.signal_dbm = Some(dbm);
                            }
                        }
                    }
                }
            }
        }
        Ok(st)
    }

    fn scan(&self) -> io::Result<Vec<WifiNetwork>> {
        let _ = self.command("SCAN")?;
        std::thread::sleep(Duration::from_millis(250));
        let raw = self.command("SCAN_RESULTS")?;
        Ok(parse_scan_results(&raw))
    }

    fn connect(&mut self, ssid: &str, psk: Option<&str>) -> io::Result<()> {
        if ssid.is_empty() {
            return Err(io::Error::new(ErrorKind::InvalidInput, "empty SSID"));
        }
        let existing_raw = self.command("LIST_NETWORKS")?;
        let saved = parse_list_networks(&existing_raw);
        let net_id = if let Some(found) = saved.into_iter().find(|n| n.ssid == ssid) {
            found.id.to_string()
        } else {
            let add_rep = self.command("ADD_NETWORK")?;
            add_rep
                .trim()
                .parse::<u32>()
                .map_err(|_| {
                    io::Error::new(ErrorKind::Other, format!("ADD_NETWORK failed: {add_rep}"))
                })?
                .to_string()
        };

        let ssid_cmd = format!("SET_NETWORK {net_id} ssid {}", quote_wpa_string(ssid));
        expect_wpa_ok(&self.command(&ssid_cmd)?, "SET_NETWORK ssid")?;

        if let Some(pass) = psk {
            if !pass.is_empty() {
                let psk_cmd = format!("SET_NETWORK {net_id} psk {}", quote_wpa_string(pass));
                expect_wpa_ok(&self.command(&psk_cmd)?, "SET_NETWORK psk")?;
            } else {
                let open_cmd = format!("SET_NETWORK {net_id} key_mgmt NONE");
                expect_wpa_ok(&self.command(&open_cmd)?, "SET_NETWORK key_mgmt NONE")?;
            }
        } else {
            let open_cmd = format!("SET_NETWORK {net_id} key_mgmt NONE");
            expect_wpa_ok(&self.command(&open_cmd)?, "SET_NETWORK key_mgmt NONE")?;
        }

        expect_wpa_ok(
            &self.command(&format!("SELECT_NETWORK {net_id}"))?,
            "SELECT_NETWORK",
        )?;
        let _ = self.command("SAVE_CONFIG");
        Ok(())
    }

    fn disconnect(&mut self) -> io::Result<()> {
        expect_wpa_ok(&self.command("DISCONNECT")?, "DISCONNECT")
    }

    fn forget(&mut self, id: u32) -> io::Result<()> {
        expect_wpa_ok(&self.command(&format!("REMOVE_NETWORK {id}"))?, "REMOVE_NETWORK")?;
        let _ = self.command("SAVE_CONFIG");
        Ok(())
    }
}

fn expect_wpa_ok(reply: &str, op: &str) -> io::Result<()> {
    if reply.trim() == "OK" {
        Ok(())
    } else {
        Err(io::Error::new(
            ErrorKind::Other,
            format!("{op} rejected by wpa_supplicant: {}", reply.trim()),
        ))
    }
}

pub fn rssi_to_bars(dbm: i32) -> u8 {
    if dbm >= -55 {
        4
    } else if dbm >= -67 {
        3
    } else if dbm >= -78 {
        2
    } else if dbm >= -88 {
        1
    } else {
        0
    }
}

pub fn quote_wpa_string(s: &str) -> String {
    let mut out = String::with_capacity(s.len() + 2);
    out.push('"');
    for ch in s.chars() {
        if ch == '"' || ch == '\\' {
            out.push('\\');
        }
        out.push(ch);
    }
    out.push('"');
    out
}

pub fn decode_wpa_ssid_escapes(raw: &str) -> String {
    let bytes = raw.as_bytes();
    let mut out: Vec<u8> = Vec::with_capacity(bytes.len());
    let mut i = 0usize;
    while i < bytes.len() {
        if bytes[i] == b'\\' && i + 1 < bytes.len() {
            match bytes[i + 1] {
                b'x' | b'X' if i + 3 < bytes.len() => {
                    if let Ok(val) = u8::from_str_radix(&raw[i + 2..i + 4], 16) {
                        out.push(val);
                        i += 4;
                        continue;
                    }
                }
                b'\\' => {
                    out.push(b'\\');
                    i += 2;
                    continue;
                }
                b'"' => {
                    out.push(b'"');
                    i += 2;
                    continue;
                }
                b't' => {
                    out.push(b'\t');
                    i += 2;
                    continue;
                }
                _ => {}
            }
        }
        out.push(bytes[i]);
        i += 1;
    }
    String::from_utf8_lossy(&out).into_owned()
}

pub fn parse_status(raw: &str) -> WifiStatus {
    let mut st = WifiStatus::default();
    for line in raw.lines() {
        let Some((k, v)) = line.split_once('=') else {
            continue;
        };
        let key = k.trim();
        let val = v.trim();
        match key {
            "wpa_state" => st.state = val.to_string(),
            "ssid" => st.ssid = decode_wpa_ssid_escapes(val),
            "bssid" => st.bssid = val.to_string(),
            "ip_address" => st.ip_address = val.to_string(),
            "freq" => st.freq_mhz = val.parse::<u32>().unwrap_or(0),
            _ => {}
        }
    }
    st
}

pub fn parse_scan_results(raw: &str) -> Vec<WifiNetwork> {
    let mut best_by_ssid: HashMap<String, WifiNetwork> = HashMap::new();
    for line in raw.lines() {
        let trimmed = line.trim();
        if trimmed.is_empty() || trimmed.starts_with("bssid ") {
            continue;
        }
        let cols: Vec<&str> = line.split('\t').collect();
        if cols.len() < 5 {
            continue;
        }
        let bssid = cols[0].trim().to_string();
        let freq_mhz = cols[1].trim().parse::<u32>().unwrap_or(0);
        let rssi_dbm = cols[2].trim().parse::<i32>().unwrap_or(-100);
        let flags = cols[3].trim().to_string();
        let ssid = decode_wpa_ssid_escapes(cols[4].trim());
        if ssid.is_empty() {
            continue;
        }
        let is_secured = flags.contains("WPA")
            || flags.contains("WEP")
            || flags.contains("SAE")
            || flags.contains("EAP")
            || flags.contains("RSN");
        let entry = WifiNetwork {
            ssid: ssid.clone(),
            bssid,
            freq_mhz,
            rssi_dbm,
            signal_bars: rssi_to_bars(rssi_dbm),
            flags,
            is_secured,
        };
        match best_by_ssid.get(&ssid) {
            Some(prev) if prev.rssi_dbm >= entry.rssi_dbm => {}
            _ => {
                best_by_ssid.insert(ssid, entry);
            }
        }
    }
    let mut out: Vec<WifiNetwork> = best_by_ssid.into_values().collect();
    out.sort_by(|a, b| b.rssi_dbm.cmp(&a.rssi_dbm).then_with(|| a.ssid.cmp(&b.ssid)));
    out
}

pub fn parse_list_networks(raw: &str) -> Vec<SavedNetwork> {
    let mut out = Vec::new();
    for line in raw.lines() {
        let trimmed = line.trim();
        if trimmed.is_empty() || trimmed.starts_with("network id") {
            continue;
        }
        let cols: Vec<&str> = line.split('\t').collect();
        if cols.len() < 2 {
            continue;
        }
        let Ok(id) = cols[0].trim().parse::<u32>() else {
            continue;
        };
        out.push(SavedNetwork {
            id,
            ssid: decode_wpa_ssid_escapes(cols[1].trim()),
            bssid: cols.get(2).map(|s| s.trim().to_string()).unwrap_or_default(),
            flags: cols.get(3).map(|s| s.trim().to_string()).unwrap_or_default(),
        });
    }
    out
}

/// Deterministic in-memory Wi-Fi simulator for tests and host UI simulator.
#[derive(Debug, Clone)]
pub struct SimWifi {
    pub current: WifiStatus,
    pub available: Vec<WifiNetwork>,
    pub expected_passwords: HashMap<String, String>,
}

impl Default for SimWifi {
    fn default() -> Self {
        let mut expected = HashMap::new();
        expected.insert("Workshop5G".to_string(), "correct-pass".to_string());
        expected.insert("Lab24G".to_string(), "lab-secret".to_string());
        Self {
            current: WifiStatus {
                state: "COMPLETED".to_string(),
                ssid: "Workshop5G".to_string(),
                bssid: "aa:bb:cc:11:22:33".to_string(),
                ip_address: "192.168.1.146".to_string(),
                freq_mhz: 5180,
                signal_dbm: Some(-52),
            },
            available: vec![
                WifiNetwork {
                    ssid: "Workshop5G".to_string(),
                    bssid: "aa:bb:cc:11:22:33".to_string(),
                    freq_mhz: 5180,
                    rssi_dbm: -52,
                    signal_bars: 4,
                    flags: "[WPA2-PSK-CCMP][ESS]".to_string(),
                    is_secured: true,
                },
                WifiNetwork {
                    ssid: "Lab24G".to_string(),
                    bssid: "aa:bb:cc:44:55:66".to_string(),
                    freq_mhz: 2437,
                    rssi_dbm: -68,
                    signal_bars: 2,
                    flags: "[WPA2-PSK-CCMP][ESS]".to_string(),
                    is_secured: true,
                },
                WifiNetwork {
                    ssid: "GuestOpen".to_string(),
                    bssid: "aa:bb:cc:77:88:99".to_string(),
                    freq_mhz: 2412,
                    rssi_dbm: -81,
                    signal_bars: 1,
                    flags: "[ESS]".to_string(),
                    is_secured: false,
                },
            ],
            expected_passwords: expected,
        }
    }
}

impl WifiControl for SimWifi {
    fn status(&self) -> io::Result<WifiStatus> {
        Ok(self.current.clone())
    }

    fn scan(&self) -> io::Result<Vec<WifiNetwork>> {
        Ok(self.available.clone())
    }

    fn connect(&mut self, ssid: &str, psk: Option<&str>) -> io::Result<()> {
        let Some(net) = self.available.iter().find(|n| n.ssid == ssid).cloned() else {
            return Err(io::Error::new(
                ErrorKind::NotFound,
                format!("network '{ssid}' not found in scan results"),
            ));
        };
        if net.is_secured {
            if let Some(exp) = self.expected_passwords.get(ssid) {
                if psk != Some(exp.as_str()) {
                    return Err(io::Error::new(
                        ErrorKind::PermissionDenied,
                        "invalid WPA passphrase",
                    ));
                }
            } else if psk.unwrap_or("").len() < 8 {
                return Err(io::Error::new(
                    ErrorKind::InvalidInput,
                    "WPA passphrase must be >= 8 characters",
                ));
            }
        }
        self.current = WifiStatus {
            state: "COMPLETED".to_string(),
            ssid: net.ssid,
            bssid: net.bssid,
            ip_address: "192.168.1.201".to_string(),
            freq_mhz: net.freq_mhz,
            signal_dbm: Some(net.rssi_dbm),
        };
        Ok(())
    }

    fn disconnect(&mut self) -> io::Result<()> {
        self.current = WifiStatus {
            state: "DISCONNECTED".to_string(),
            ..WifiStatus::default()
        };
        Ok(())
    }

    fn forget(&mut self, _id: u32) -> io::Result<()> {
        self.disconnect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::thread;

    #[test]
    fn pure_wpa_parsers_and_escaping_work() {
        let st = parse_status(
            "bssid=aa:bb:cc:dd:ee:ff\n\
             freq=5180\n\
             ssid=My\\x20Caf\\xc3\\xa9\n\
             wpa_state=COMPLETED\n\
             ip_address=192.168.1.146\n",
        );
        assert_eq!(st.state, "COMPLETED");
        assert_eq!(st.ssid, "My Café");
        assert_eq!(st.ip_address, "192.168.1.146");
        assert_eq!(st.freq_mhz, 5180);

        let scan = parse_scan_results(
            "bssid / frequency / signal level / flags / ssid\n\
             11:22:33:44:55:66\t2412\t-74\t[WPA2-PSK-CCMP][ESS]\tWorkshop\n\
             11:22:33:44:55:77\t5180\t-52\t[WPA2-PSK-CCMP][ESS]\tWorkshop\n\
             11:22:33:44:55:88\t2437\t-80\t[ESS]\t\n\
             11:22:33:44:55:99\t2462\t-65\t[ESS]\tOpenGuest\n",
        );
        assert_eq!(scan.len(), 2);
        assert_eq!(scan[0].ssid, "Workshop");
        assert_eq!(scan[0].rssi_dbm, -52);
        assert_eq!(scan[0].signal_bars, 4);
        assert!(scan[0].is_secured);
        assert_eq!(scan[1].ssid, "OpenGuest");
        assert!(!scan[1].is_secured);
        assert_eq!(scan[1].signal_bars, 3);

        assert_eq!(quote_wpa_string(r#"a"b\c"#), r#""a\"b\\c""#);
        let saved = parse_list_networks(
            "network id / ssid / bssid / flags\n0\tWorkshop\tany\t[CURRENT]\n",
        );
        assert_eq!(saved.len(), 1);
        assert_eq!(saved[0].id, 0);
        assert_eq!(saved[0].ssid, "Workshop");
    }

    #[test]
    fn mock_wpa_supplicant_dgram_socket_roundtrip_and_cleanup() {
        let tmp = std::env::temp_dir().join(format!(
            "k2screen-wpa-test-{}-{}",
            std::process::id(),
            CLIENT_SEQ.fetch_add(1, Ordering::Relaxed)
        ));
        let client_dir = tmp.join("client");
        let ctrl_sock = tmp.join("wlan0");
        fs::create_dir_all(&client_dir).unwrap();

        let srv = UnixDatagram::bind(&ctrl_sock).unwrap();
        srv.set_read_timeout(Some(Duration::from_secs(2))).unwrap();

        let srv_handle = thread::spawn(move || {
            let mut buf = [0u8; 2048];
            let mut saw_remove = false;
            loop {
                let Ok((n, peer)) = srv.recv_from(&mut buf) else {
                    break;
                };
                let cmd = std::str::from_utf8(&buf[..n]).unwrap_or("");
                let peer_path = peer.as_pathname().unwrap();
                let resp = match cmd {
                    "STATUS" => {
                        // First emit an unsolicited event that client must ignore!
                        let _ = srv.send_to(b"<3>CTRL-EVENT-SCAN-STARTED ", peer_path);
                        "wpa_state=COMPLETED\nssid=TestNet\nip_address=10.0.0.5\nfreq=2437\n"
                    }
                    "SIGNAL_POLL" => "RSSI=-49\nLINKSPEED=866\n",
                    "SCAN" => "OK\n",
                    "SCAN_RESULTS" => {
                        "bssid / frequency / signal level / flags / ssid\n\
                         aa:bb:cc:dd:ee:01\t5180\t-50\t[WPA2-PSK-CCMP][ESS]\tTestNet\n"
                    }
                    "LIST_NETWORKS" => "network id / ssid / bssid / flags\n0\tTestNet\tany\t[CURRENT]\n",
                    s if s.starts_with("SET_NETWORK") => "OK\n",
                    s if s.starts_with("SELECT_NETWORK") => "OK\n",
                    "DISCONNECT" | "SAVE_CONFIG" => "OK\n",
                    "REMOVE_NETWORK 0" => {
                        saw_remove = true;
                        "OK\n"
                    }
                    _ => "FAIL\n",
                };
                srv.send_to(resp.as_bytes(), peer_path).unwrap();
                if saw_remove && cmd == "SAVE_CONFIG" {
                    break;
                }
            }
        });

        let local_path;
        {
            let mut cli = WpaSupplicantClient::connect(&ctrl_sock, &client_dir).unwrap();
            local_path = cli.local_socket_path().to_path_buf();
            assert!(local_path.exists());

            let st = cli.status().unwrap();
            assert_eq!(st.state, "COMPLETED");
            assert_eq!(st.ssid, "TestNet");
            assert_eq!(st.signal_dbm, Some(-49));

            let nets = cli.scan().unwrap();
            assert_eq!(nets.len(), 1);
            assert_eq!(nets[0].ssid, "TestNet");

            cli.connect("TestNet", Some("password123")).unwrap();
            cli.disconnect().unwrap();
            cli.forget(0).unwrap();
        }
        // Verify ephemeral client socket cleaned up on Drop
        assert!(!local_path.exists());
        srv_handle.join().unwrap();
        let _ = fs::remove_dir_all(&tmp);
    }

    #[test]
    fn sim_wifi_connect_and_error_paths() {
        let mut sim = SimWifi::default();
        assert_eq!(sim.status().unwrap().ssid, "Workshop5G");
        assert!(sim.scan().unwrap().len() >= 3);
        assert!(sim.connect("Workshop5G", Some("wrong")).is_err());
        sim.connect("Lab24G", Some("lab-secret")).unwrap();
        assert_eq!(sim.status().unwrap().ssid, "Lab24G");
        // Open network needs no password; unknown network fails
        sim.connect("GuestOpen", None).unwrap();
        assert_eq!(sim.status().unwrap().ssid, "GuestOpen");
        assert!(sim.connect("NoSuchSsid", None).is_err());
        // Secured network without entry in expected_passwords requires >= 8 chars
        sim.available.push(WifiNetwork {
            ssid: "CustomWPA".into(),
            bssid: "aa:bb:cc:dd:ee:99".into(),
            freq_mhz: 2437,
            rssi_dbm: -62,
            signal_bars: rssi_to_bars(-62),
            flags: "[WPA2-PSK]".into(),
            is_secured: true,
        });
        assert!(sim.connect("CustomWPA", Some("short")).is_err());
        sim.connect("CustomWPA", Some("longenough123")).unwrap();
        assert_eq!(sim.status().unwrap().ssid, "CustomWPA");
        sim.forget(0).unwrap();
        assert_eq!(sim.status().unwrap().state, "DISCONNECTED");

        // Verify rssi_to_bars thresholds across full dBm range
        assert_eq!(rssi_to_bars(-45), 4);
        assert_eq!(rssi_to_bars(-62), 3);
        assert_eq!(rssi_to_bars(-72), 2);
        assert_eq!(rssi_to_bars(-82), 1);
        assert_eq!(rssi_to_bars(-95), 0);
    }
}
