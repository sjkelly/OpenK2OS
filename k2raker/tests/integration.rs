//! End-to-end protocol integration tests for `k2raker` (HTTP/1.1 + RFC 6455 WebSocket +
//! JSON-RPC 2.0 single/batch + mock `/tmp/klippy_uds` + OrcaSlicer multipart upload +
//! `k2gcode` object preprocessing & `.thumbs/` extraction + HTTP `Range` streaming +
//! print job history + `$OKL_SHIM_STATE_DIR` supervision + authorization security).

use std::fs;
use std::io::{Read, Write};
use std::net::{SocketAddr, TcpListener, TcpStream};
use std::os::unix::net::UnixListener;
use std::process::Command;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant};

use data_encoding::BASE64;
use k2raker::config::MoonrakerConfig;
use k2raker::http::{sha256_hex, HttpApp};
use k2raker::klippy::KLIPPY_ETX;
use k2raker::rpc::{AppOptions, AppRouter};
use k2raker::ws::{OPCODE_CLOSE, OPCODE_TEXT};
use k2raker::StopPipe;
use memchr::memchr;
use serde_json::{json, Value};

/// Minimal valid 2x2 RGBA PNG image bytes for real `k2gcode` thumbnail extraction tests.
fn make_valid_png_b64() -> String {
    // 1x1 valid RGBA PNG
    "iVBORw0KGgoAAAANSUhEUgAAAAEAAAABCAYAAAAfFcSJAAAADUlEQVR42mNk+M9QDwADhgGAWjR9awAAAABJRU5ErkJggg=="
        .to_string()
}

fn build_masked_ws_frame(opcode: u8, payload: &[u8]) -> Vec<u8> {
    let mask = [0x37, 0xFA, 0x21, 0x3D];
    let mut out = Vec::with_capacity(14 + payload.len());
    out.push(0x80 | (opcode & 0x0F));
    let len = payload.len();
    if len <= 125 {
        out.push(0x80 | (len as u8));
    } else if len <= 65535 {
        out.push(0x80 | 126);
        out.extend_from_slice(&(len as u16).to_be_bytes());
    } else {
        out.push(0x80 | 127);
        out.extend_from_slice(&(len as u64).to_be_bytes());
    }
    out.extend_from_slice(&mask);
    for (i, &b) in payload.iter().enumerate() {
        out.push(b ^ mask[i & 3]);
    }
    out
}

fn read_ws_frame(stream: &mut TcpStream) -> (u8, Vec<u8>) {
    let mut hdr = [0u8; 2];
    stream.read_exact(&mut hdr).unwrap();
    let opcode = hdr[0] & 0x0F;
    let len7 = (hdr[1] & 0x7F) as usize;
    let len = if len7 <= 125 {
        len7
    } else if len7 == 126 {
        let mut b = [0u8; 2];
        stream.read_exact(&mut b).unwrap();
        u16::from_be_bytes(b) as usize
    } else {
        let mut b = [0u8; 8];
        stream.read_exact(&mut b).unwrap();
        u64::from_be_bytes(b) as usize
    };
    let mut payload = vec![0u8; len];
    if len > 0 {
        stream.read_exact(&mut payload).unwrap();
    }
    (opcode, payload)
}

fn http_raw_request(addr: SocketAddr, req: &[u8], is_head: bool) -> (u16, String, Vec<u8>) {
    let mut s = TcpStream::connect(addr).unwrap();
    s.set_read_timeout(Some(Duration::from_secs(10))).unwrap();
    s.write_all(req).unwrap();
    s.flush().unwrap();

    let mut hdr = Vec::new();
    let mut b = [0u8; 1];
    while !hdr.ends_with(b"\r\n\r\n") {
        s.read_exact(&mut b).unwrap();
        hdr.push(b[0]);
    }
    let hdr_str = String::from_utf8(hdr).unwrap();
    let status: u16 = hdr_str
        .lines()
        .next()
        .unwrap()
        .split_whitespace()
        .nth(1)
        .unwrap()
        .parse()
        .unwrap();
    let mut clen = 0usize;
    for line in hdr_str.lines().skip(1) {
        if let Some((k, v)) = line.split_once(':') {
            if k.trim().eq_ignore_ascii_case("content-length") {
                clen = v.trim().parse().unwrap();
            }
        }
    }
    let mut body = vec![
        0u8;
        if is_head || status == 204 || status == 304 {
            0
        } else {
            clen
        }
    ];
    if !body.is_empty() {
        s.read_exact(&mut body).unwrap();
    }
    (status, hdr_str, body)
}

#[test]
fn cli_version_and_instant_cold_boot_bind_without_klippy() {
    let bin = env!("CARGO_BIN_EXE_k2raker");
    let ver_out = Command::new(bin).arg("--version").output().unwrap();
    assert!(ver_out.status.success());
    let ver_txt = String::from_utf8(ver_out.stdout).unwrap();
    assert_eq!(
        ver_txt.trim(),
        "k2raker 0.1.0 (Moonraker v0.9.3-k2-rust API 1.4.0)"
    );

    let tmp = std::env::temp_dir().join(format!("k2raker-cli-e2e-{}", fastrand::u64(..)));
    fs::create_dir_all(tmp.join("config")).unwrap();

    // Pick ephemeral port
    let port = {
        let l = TcpListener::bind("127.0.0.1:0").unwrap();
        l.local_addr().unwrap().port()
    };
    let conf_path = tmp.join("config/moonraker.conf");
    fs::write(
        &conf_path,
        format!(
            "[server]\nhost: 127.0.0.1\nport: {port}\nklippy_uds_address: {}\n",
            tmp.join("missing_klippy_uds").display()
        ),
    )
    .unwrap();

    let log_path = tmp.join("logs/moonraker.log");
    let mut child = Command::new(bin)
        .arg("-d")
        .arg(&tmp)
        .arg("-c")
        .arg(&conf_path)
        .arg("-l")
        .arg(&log_path)
        .spawn()
        .unwrap();

    let addr: SocketAddr = format!("127.0.0.1:{port}").parse().unwrap();
    let deadline = Instant::now() + Duration::from_secs(3);
    let mut connected = false;
    while Instant::now() < deadline {
        if TcpStream::connect(addr).is_ok() {
            connected = true;
            break;
        }
        thread::sleep(Duration::from_millis(10));
    }
    assert!(connected, "k2raker daemon did not bind within timeout");

    let (st, _, body) = http_raw_request(
        addr,
        b"GET /server/info HTTP/1.1\r\nHost: 127.0.0.1\r\nConnection: close\r\n\r\n",
        false,
    );
    assert_eq!(st, 200);
    let info: Value = serde_json::from_slice(&body).unwrap();
    assert_eq!(info["result"]["klippy_connected"], false);
    assert_eq!(info["result"]["api_version"], json!([1, 4, 0]));
    assert_eq!(info["result"]["failed_components"], json!([]));
    assert_eq!(info["result"]["warnings"], json!([]));

    // Send SIGTERM and verify clean exit
    unsafe {
        libc::kill(child.id() as libc::pid_t, libc::SIGTERM);
    }
    let exit_status = child.wait().unwrap();
    assert!(exit_status.success());
    assert!(log_path.is_file());
    let _ = fs::remove_dir_all(&tmp);
}

#[test]
fn full_stack_mainsail_helixscreen_orcaslicer_klippy_and_history_e2e() {
    let tmp = std::env::temp_dir().join(format!("k2raker-full-e2e-{}", fastrand::u64(..)));
    let real_gcodes = tmp.join("udisk_gcodes");
    let pdata = tmp.join("printer_data_mainline");
    let shim_dir = tmp.join("shim");
    fs::create_dir_all(&real_gcodes).unwrap();
    fs::create_dir_all(pdata.join("config")).unwrap();
    fs::create_dir_all(&shim_dir).unwrap();
    fs::write(shim_dir.join("klipper.running"), b"").unwrap();
    fs::write(shim_dir.join("moonraker.running"), b"").unwrap();

    // Symlink `<pdata>/gcodes` -> `real_gcodes` just like K2OS `/mnt/UDISK/printer_data/gcodes`!
    std::os::unix::fs::symlink(&real_gcodes, pdata.join("gcodes")).unwrap();

    let uds_path = tmp.join("klippy_uds");
    let klippy_listener = UnixListener::bind(&uds_path).unwrap();
    let scripts_received: Arc<Mutex<Vec<String>>> = Arc::new(Mutex::new(Vec::new()));
    let scripts_srv = Arc::clone(&scripts_received);

    // Spawn mock Klippy UDS speaking 0x03-delimited JSON
    let mock_klippy = thread::spawn(move || {
        let (mut stream, _) = klippy_listener.accept().unwrap();
        let writer = Arc::new(Mutex::new(stream.try_clone().unwrap()));
        let send_etx = |w: &Arc<Mutex< std::os::unix::net::UnixStream >>, val: &Value| {
            let mut bytes = serde_json::to_vec(val).unwrap();
            bytes.push(KLIPPY_ETX);
            let mut g = w.lock().unwrap();
            let _ = g.write_all(&bytes);
            let _ = g.flush();
        };

        let mut rx = Vec::new();
        let mut chunk = [0u8; 4096];
        loop {
            let n = match stream.read(&mut chunk) {
                Ok(0) | Err(_) => return,
                Ok(n) => n,
            };
            rx.extend_from_slice(&chunk[..n]);
            while let Some(pos) = memchr(KLIPPY_ETX, &rx) {
                let raw: Vec<u8> = rx.drain(..=pos).collect();
                let req: Value = serde_json::from_slice(&raw[..raw.len() - 1]).unwrap();
                let id = req["id"].as_u64().unwrap();
                let method = req["method"].as_str().unwrap();

                match method {
                    "info" => {
                        send_etx(
                            &writer,
                            &json!({
                                "id": id,
                                "result": {
                                    "state": "ready",
                                    "state_message": "Printer is ready",
                                    "hostname": "k2plus",
                                    "klipper_path": "/opt/k2-openklipper",
                                    "python_path": "/usr/bin/python3",
                                    "process_id": 424,
                                    "user_id": 0,
                                    "group_id": 0,
                                    "software_version": "d7cea5b",
                                    "cpu_info": "2 core ARMv7 Processor rev 5 (v7l)"
                                }
                            }),
                        );
                    }
                    "gcode/subscribe_output" => {
                        send_etx(&writer, &json!({ "id": id, "result": {} }));
                    }
                    "objects/list" => {
                        send_etx(
                            &writer,
                            &json!({
                                "id": id,
                                "result": {
                                    "objects": [
                                        "webhooks",
                                        "heaters",
                                        "extruder",
                                        "heater_bed",
                                        "temperature_sensor motor_x_mcu",
                                        "print_stats",
                                        "virtual_sdcard",
                                        "display_status",
                                        "pause_resume",
                                        "exclude_object",
                                        "toolhead"
                                    ]
                                }
                            }),
                        );
                    }
                    "objects/query" => {
                        send_etx(
                            &writer,
                            &json!({
                                "id": id,
                                "result": {
                                    "eventtime": 100.0,
                                    "status": {
                                        "heaters": {
                                            "available_heaters": ["extruder", "heater_bed"],
                                            "available_sensors": ["extruder", "heater_bed", "temperature_sensor motor_x_mcu"],
                                            "available_monitors": []
                                        },
                                        "print_stats": {
                                            "state": "standby",
                                            "filename": "",
                                            "total_duration": 0.0,
                                            "print_duration": 0.0,
                                            "filament_used": 0.0
                                        },
                                        "extruder": { "temperature": 215.5, "target": 220.0 }
                                    }
                                }
                            }),
                        );
                    }
                    "objects/subscribe" => {
                        send_etx(
                            &writer,
                            &json!({
                                "id": id,
                                "result": {
                                    "eventtime": 101.0,
                                    "status": {
                                        "webhooks": { "state": "ready", "state_message": "Printer is ready", "can_force_stop_homing": true },
                                        "extruder": { "temperature": 215.5, "target": 220.0, "power": 0.45 },
                                        "heater_bed": { "temperature": 60.0, "target": 60.0, "power": 0.25 },
                                        "temperature_sensor motor_x_mcu": { "temperature": 38.0 },
                                        "print_stats": { "state": "standby", "filename": "", "total_duration": 0.0, "print_duration": 0.0, "filament_used": 0.0 },
                                        "virtual_sdcard": { "progress": 0.0, "is_active": false, "file_position": 0, "file_size": 0 }
                                    }
                                }
                            }),
                        );
                    }
                    "gcode/script" => {
                        let s = req["params"]["script"].as_str().unwrap_or("").to_string();
                        scripts_srv.lock().unwrap().push(s.clone());
                        if let Some(rest) = s.strip_prefix("SDCARD_PRINT_FILE FILENAME=\"") {
                            let fname = rest.trim_end_matches('"');
                            // Simulate Klipper starting & finishing the print!
                            send_etx(
                                &writer,
                                &json!({
                                    "method": "process_gcode_response",
                                    "params": { "response": "// action:prompt_begin Starting K2 print" }
                                }),
                            );
                            send_etx(
                                &writer,
                                &json!({
                                    "method": "process_status_update",
                                    "params": {
                                        "eventtime": 110.0,
                                        "status": {
                                            "print_stats": {
                                                "state": "printing",
                                                "filename": fname,
                                                "total_duration": 1.0,
                                                "print_duration": 0.5,
                                                "filament_used": 10.0
                                            },
                                            "virtual_sdcard": {
                                                "progress": 0.5,
                                                "is_active": true,
                                                "file_position": 500,
                                                "file_size": 1000
                                            }
                                        }
                                    }
                                }),
                            );
                        }
                        send_etx(&writer, &json!({ "id": id, "result": {} }));
                    }
                    "finish_mock_print" => {
                        send_etx(
                            &writer,
                            &json!({
                                "method": "process_status_update",
                                "params": {
                                    "eventtime": 200.0,
                                    "status": {
                                        "print_stats": {
                                            "state": "complete",
                                            "total_duration": 120.0,
                                            "print_duration": 115.0,
                                            "filament_used": 450.0
                                        }
                                    }
                                }
                            }),
                        );
                        send_etx(&writer, &json!({ "id": id, "result": {} }));
                    }
                    "force_stop_homing" => {
                        send_etx(&writer, &json!({ "id": id, "result": { "ok": true } }));
                    }
                    _ => {
                        send_etx(&writer, &json!({ "id": id, "result": {} }));
                    }
                }
            }
        }
    });

    let mut cfg = MoonrakerConfig::default();
    cfg.server.klippy_uds_address = uds_path.clone();
    let mut app_opts = AppOptions::for_test(pdata.clone(), cfg);
    app_opts.shim_state_dir = Some(shim_dir.clone());
    let router = AppRouter::new(app_opts).unwrap();

    // Wait for KlippyBridge to reach Ready
    let wait_ready = Instant::now() + Duration::from_secs(5);
    while router.klippy.klippy_state().as_str() != "ready" {
        assert!(Instant::now() < wait_ready, "KlippyBridge did not reach ready");
        thread::sleep(Duration::from_millis(20));
    }

    let listener = TcpListener::bind("127.0.0.1:0").unwrap();
    let addr = listener.local_addr().unwrap();
    let stop_pipe = StopPipe::new().unwrap();
    let stop_flag = Arc::new(AtomicBool::new(false));
    let app_srv: Arc<dyn HttpApp> = Arc::clone(&router) as Arc<dyn HttpApp>;
    let stop_srv = Arc::clone(&stop_flag);
    let stop_rfd = stop_pipe.read_fd();
    let http_thread = thread::spawn(move || {
        k2raker::http::serve_http(listener, app_srv, stop_rfd, stop_srv).unwrap();
    });

    // 1. Verify auto-seeded `"K2 Chamber"` webcam + `.webcam-seeded` stamp
    assert!(pdata.join("config/.webcam-seeded").is_file());
    let (st, _, body) = http_raw_request(
        addr,
        b"GET /server/webcams/list HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n",
        false,
    );
    assert_eq!(st, 200);
    let wc_json: Value = serde_json::from_slice(&body).unwrap();
    assert_eq!(wc_json["result"]["webcams"][0]["name"], "K2 Chamber");
    assert_eq!(wc_json["result"]["webcams"][0]["stream_url"], "/webcam/");

    // 2. Verify Hark CFS `lane_data` POST + GET (`key: null`) + nested dot & array keys
    let lane_post = br##"{"namespace":"lane_data","key":"lane1","value":{"lane":"0","material":"PLA","color":"#FFFFFF"}}"##;
    let (st, _, _) = http_raw_request(
        addr,
        format!(
            "POST /server/database/item HTTP/1.1\r\nHost: localhost\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{}",
            lane_post.len(),
            std::str::from_utf8(lane_post).unwrap()
        )
        .as_bytes(),
        false,
    );
    assert_eq!(st, 200);

    let (st, _, lane_body) = http_raw_request(
        addr,
        b"GET /server/database/item?namespace=lane_data HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n",
        false,
    );
    assert_eq!(st, 200);
    let lane_val: Value = serde_json::from_slice(&lane_body).unwrap();
    assert!(lane_val["result"]["key"].is_null());
    assert_eq!(lane_val["result"]["value"]["lane1"]["material"], "PLA");

    // 3. Connect WebSocket client (HelixScreen / Mainsail) & send JSON-RPC 2.0 batch!
    let mut ws = TcpStream::connect(addr).unwrap();
    ws.set_read_timeout(Some(Duration::from_secs(5))).unwrap();
    let ws_key = BASE64.encode(b"k2raker-ws-key!!");
    ws.write_all(
        format!(
            "GET /websocket HTTP/1.1\r\n\
             Host: localhost\r\n\
             Upgrade: websocket\r\n\
             Connection: Upgrade\r\n\
             Sec-WebSocket-Key: {ws_key}\r\n\
             Sec-WebSocket-Version: 13\r\n\r\n"
        )
        .as_bytes(),
    )
    .unwrap();
    let mut up_hdr = Vec::new();
    let mut b = [0u8; 1];
    while !up_hdr.ends_with(b"\r\n\r\n") {
        ws.read_exact(&mut b).unwrap();
        up_hdr.push(b[0]);
    }
    assert!(String::from_utf8(up_hdr)
        .unwrap()
        .starts_with("HTTP/1.1 101"));

    let batch_req = serde_json::to_vec(&json!([
        {
            "jsonrpc": "2.0",
            "method": "server.connection.identify",
            "params": {
                "client_name": "Mainsail",
                "version": "2.18.2-hark.3",
                "type": "web",
                "url": "http://k2plus.local:4409"
            },
            "id": 10
        },
        {
            "jsonrpc": "2.0",
            "method": "printer.objects.subscribe",
            "params": {
                "objects": {
                    "print_stats": null,
                    "virtual_sdcard": ["progress"]
                }
            },
            "id": 11
        }
    ]))
    .unwrap();
    ws.write_all(&build_masked_ws_frame(OPCODE_TEXT, &batch_req))
        .unwrap();
    let batch_resp: Value = loop {
        let (op, batch_pay) = read_ws_frame(&mut ws);
        assert_eq!(op, OPCODE_TEXT);
        let val: Value = serde_json::from_slice(&batch_pay).unwrap();
        if val.is_array() {
            break val;
        }
    };
    assert_eq!(batch_resp[0]["id"], 10);
    assert!(batch_resp[0]["result"]["connection_id"].as_u64().unwrap() >= 1);
    assert_eq!(batch_resp[1]["id"], 11);
    assert_eq!(batch_resp[1]["result"]["status"]["print_stats"]["state"], "standby");

    // 4. OrcaSlicer `POST /api/files/local` streaming multipart upload with embedded PNG thumbnail,
    //    multi-object OrcaSlicer G-code, SHA-256 `checksum`, and `print=true`!
    let png_b64 = make_valid_png_b64();
    let gcode = format!(
        "; HEADER_BLOCK_START\n\
         ; generated by OrcaSlicer 2.3.2 on 2026-12-10\n\
         ; HEADER_BLOCK_END\n\
         ; thumbnail begin 1x1 {}\n\
         ; {}\n\
         ; thumbnail end\n\
         G90\n\
         M83\n\
         ; printing object Benchy_Part.stl id:0 copy 0\n\
         G0 X50 Y50 F12000\n\
         G1 X90 Y50 E1.2 F2400\n\
         G1 X90 Y90 E1.2\n\
         G1 X50 Y90 E1.2\n\
         G1 X50 Y50 E1.2\n\
         ; stop printing object Benchy_Part.stl id:0 copy 0\n\
         M84\n\
         ; layer_height = 0.2\n\
         ; total layers count = 42\n\
         ; filament_type = PLA\n\
         ; filament used [mm] = 1500.0\n\
         ; estimated printing time (normal mode) = 15m 20s\n",
        png_b64.len(),
        png_b64
    );
    let cksum = sha256_hex(gcode.as_bytes());
    let boundary = "----OrcaSlicerUploadBoundary";
    let mp_body = format!(
        "--{boundary}\r\n\
         Content-Disposition: form-data; name=\"file\"; filename=\"orca_benchy.gcode\"\r\n\
         Content-Type: application/octet-stream\r\n\r\n\
         {gcode}\r\n\
         --{boundary}\r\n\
         Content-Disposition: form-data; name=\"print\"\r\n\r\n\
         true\r\n\
         --{boundary}\r\n\
         Content-Disposition: form-data; name=\"checksum\"\r\n\r\n\
         {cksum}\r\n\
         --{boundary}--\r\n"
    );
    let (st_up, hdr_up, body_up) = http_raw_request(
        addr,
        format!(
            "POST /api/files/local HTTP/1.1\r\n\
             Host: 127.0.0.1\r\n\
             Content-Type: multipart/form-data; boundary={boundary}\r\n\
             Content-Length: {}\r\n\
             Connection: close\r\n\r\n{}",
            mp_body.len(),
            mp_body
        )
        .as_bytes(),
        false,
    );
    assert_eq!(st_up, 201, "upload resp: {}", String::from_utf8_lossy(&body_up));
    assert!(hdr_up.contains("Location: http://127.0.0.1/api/files/moonraker/gcodes/orca_benchy.gcode\r\n"));
    let up_val: Value = serde_json::from_slice(&body_up).unwrap();
    assert_eq!(up_val["print_started"], true);
    assert_eq!(up_val["action"], "create_file");

    // Verify `k2gcode` injected `EXCLUDE_OBJECT_DEFINE` on disk and extracted `.thumbs/orca_benchy-1x1.png`!
    let disk_gcode = fs::read_to_string(real_gcodes.join("orca_benchy.gcode")).unwrap();
    assert!(disk_gcode.contains("EXCLUDE_OBJECT_DEFINE NAME=Benchy_Part_stl_id_0_copy_0"));
    assert!(real_gcodes.join(".thumbs/orca_benchy-1x1.png").is_file());

    // Verify `GET /server/files/gcodes/.thumbs/orca_benchy-1x1.png` with `Range: bytes=0-7` returns PNG magic!
    let (st_png, _, png_head) = http_raw_request(
        addr,
        b"GET /server/files/gcodes/.thumbs/orca_benchy-1x1.png HTTP/1.1\r\n\
          Host: localhost\r\n\
          Range: bytes=0-7\r\n\
          Connection: close\r\n\r\n",
        false,
    );
    assert_eq!(st_png, 206);
    assert_eq!(&png_head, b"\x89PNG\r\n\x1a\n");

    // Verify OctoPrint `/api/job` & `/api/printer` return unwrapped `"Printing"` state!
    let (st_oj, _, b_oj) = http_raw_request(
        addr,
        b"GET /api/job HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n",
        false,
    );
    assert_eq!(st_oj, 200);
    let oj: Value = serde_json::from_slice(&b_oj).unwrap();
    assert_eq!(oj["state"], "Printing");
    assert_eq!(oj["job"]["file"]["name"], "orca_benchy.gcode");

    let (st_op, _, b_op) = http_raw_request(
        addr,
        b"GET /api/printer HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n",
        false,
    );
    assert_eq!(st_op, 200);
    let op_val: Value = serde_json::from_slice(&b_op).unwrap();
    assert_eq!(op_val["state"]["flags"]["printing"], true);
    assert_eq!(op_val["temperature"]["tool0"]["target"], 220.0);

    // Verify WS client received `notify_filelist_changed`, `notify_gcode_response` (`// action:prompt_*`),
    // `notify_history_changed` (`added`), and filtered `notify_status_update`!
    let mut saw_prompt = false;
    let mut saw_status = false;
    for _ in 0..8 {
        let (fop, fpay) = read_ws_frame(&mut ws);
        assert_eq!(fop, OPCODE_TEXT);
        let msg: Value = serde_json::from_slice(&fpay).unwrap();
        match msg["method"].as_str().unwrap_or("") {
            "notify_gcode_response" => {
                if msg["params"][0]
                    .as_str()
                    .unwrap_or("")
                    .starts_with("// action:prompt_begin")
                {
                    saw_prompt = true;
                }
            }
            "notify_status_update" => {
                if msg["params"][0]["print_stats"]["state"] == "printing" {
                    saw_status = true;
                }
            }
            _ => {}
        }
        if saw_prompt && saw_status {
            break;
        }
    }
    assert!(saw_prompt, "expected // action:prompt_begin over WebSocket");
    assert!(saw_status, "expected filtered notify_status_update over WebSocket");

    // Verify deleting an actively printing G-code file is blocked!
    let (st_del_busy, _, _) = http_raw_request(
        addr,
        b"DELETE /server/files/gcodes/orca_benchy.gcode HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n",
        false,
    );
    assert!(matches!(st_del_busy, 403 | 409));

    // Complete the print and verify `server.history.totals` + `server.history.list`!
    let _ = router
        .klippy
        .call_raw_klippy("finish_mock_print", json!({}))
        .unwrap();
    thread::sleep(Duration::from_millis(50));

    let (st_ht, _, b_ht) = http_raw_request(
        addr,
        b"GET /server/history/totals HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n",
        false,
    );
    assert_eq!(st_ht, 200);
    let ht: Value = serde_json::from_slice(&b_ht).unwrap();
    assert_eq!(ht["result"]["job_totals"]["total_jobs"], 1);

    let (st_hl, _, b_hl) = http_raw_request(
        addr,
        b"GET /server/history/list?limit=2 HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n",
        false,
    );
    assert_eq!(st_hl, 200);
    let hl: Value = serde_json::from_slice(&b_hl).unwrap();
    assert_eq!(hl["result"]["jobs"][0]["status"], "completed");
    assert_eq!(hl["result"]["jobs"][0]["metadata"]["slicer"], "OrcaSlicer");

    // 5. Verify Moonraker bare-flag `/printer/objects/query?print_stats&extruder=temperature,target&_=...`,
    //    custom K2 webhook `/printer/force_stop_homing`, `$OKL_SHIM_STATE_DIR` `/machine/services/restart`,
    //    untrusted `POST /access/login` rejection (`401`), and WS `access.oneshot_token` -> HTTP `?token=`!
    let (st_oq, _, b_oq) = http_raw_request(
        addr,
        b"GET /printer/objects/query?print_stats&extruder=temperature,target&_=1700000000 HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n",
        false,
    );
    assert_eq!(st_oq, 200);
    let oq: Value = serde_json::from_slice(&b_oq).unwrap();
    assert!(oq["result"]["status"]["extruder"].is_object());
    assert!(oq["result"]["status"].get("_").is_none());

    // Untrusted external IP (`X-Real-IP: 8.8.8.8` from loopback proxy) MUST get 401 on `POST /access/login`!
    let (st_untrusted_login, _, _) = http_raw_request(
        addr,
        b"POST /access/login HTTP/1.1\r\nHost: localhost\r\nX-Real-IP: 8.8.8.8\r\nContent-Length: 0\r\nConnection: close\r\n\r\n",
        false,
    );
    assert_eq!(st_untrusted_login, 401);

    // Oneshot token minted over WebSocket MUST authorize an untrusted HTTP download (`?token=`)!
    let ws_tok_req = br#"{"jsonrpc":"2.0","method":"access.oneshot_token","id":99}"#;
    ws.write_all(&build_masked_ws_frame(OPCODE_TEXT, ws_tok_req))
        .unwrap();
    let oneshot_tok = loop {
        let (op, pay) = read_ws_frame(&mut ws);
        assert_eq!(op, OPCODE_TEXT);
        let val: Value = serde_json::from_slice(&pay).unwrap();
        if val.get("id") == Some(&json!(99)) {
            break val["result"].as_str().unwrap().to_string();
        }
    };
    let (st_tok_ok, _, _) = http_raw_request(
        addr,
        format!(
            "GET /server/info?token={oneshot_tok} HTTP/1.1\r\nHost: localhost\r\nX-Real-IP: 8.8.8.8\r\nConnection: close\r\n\r\n"
        )
        .as_bytes(),
        false,
    );
    assert_eq!(st_tok_ok, 200);

    let (st_fsh, _, b_fsh) = http_raw_request(
        addr,
        b"POST /printer/force_stop_homing HTTP/1.1\r\nHost: localhost\r\nContent-Length: 0\r\nConnection: close\r\n\r\n",
        false,
    );
    assert_eq!(st_fsh, 200);
    let fsh: Value = serde_json::from_slice(&b_fsh).unwrap();
    assert_eq!(fsh["result"]["ok"], true);

    let (st_svc, _, _) = http_raw_request(
        addr,
        b"POST /machine/services/restart?service=klipper HTTP/1.1\r\nHost: localhost\r\nContent-Length: 0\r\nConnection: close\r\n\r\n",
        false,
    );
    assert_eq!(st_svc, 200);
    let actions_log = fs::read_to_string(shim_dir.join("actions.log")).unwrap();
    assert!(actions_log.contains("restart klipper"));

    // Path traversal attempt MUST be blocked!
    let (st_trav, _, _) = http_raw_request(
        addr,
        b"GET /server/files/gcodes/..%2F..%2Fetc%2Fpasswd HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n",
        false,
    );
    assert!(matches!(st_trav, 400 | 403 | 404));

    let _ = ws.write_all(&build_masked_ws_frame(OPCODE_CLOSE, &1000u16.to_be_bytes()));
    drop(ws);

    stop_flag.store(true, Ordering::SeqCst);
    stop_pipe.trigger();
    http_thread.join().unwrap();
    router.shutdown();
    let _ = mock_klippy.join();
    let _ = fs::remove_dir_all(&tmp);
}

#[test]
fn gz_only_mainsail_sendfile_transparent_gunzip_fallback_and_large_stream_dontneed_e2e() {
    use flate2::read::GzDecoder;
    use flate2::write::GzEncoder;
    use flate2::Compression;

    let gzip_bytes = |plain: &[u8]| -> Vec<u8> {
        let mut enc = GzEncoder::new(Vec::new(), Compression::default());
        enc.write_all(plain).unwrap();
        enc.finish().unwrap()
    };

    let tmp = std::env::temp_dir().join(format!("k2raker-gz-only-e2e-{}", fastrand::u64(..)));
    let pdata = tmp.join("pdata");
    let ui_dir = tmp.join("mainsail_gz_only");
    fs::create_dir_all(pdata.join("config")).unwrap();
    fs::create_dir_all(pdata.join("gcodes")).unwrap();
    fs::create_dir_all(ui_dir.join("assets")).unwrap();
    fs::create_dir_all(ui_dir.join("fonts")).unwrap();
    fs::write(tmp.join("outside.txt"), b"FORBIDDEN").unwrap();

    // Write ONLY `.gz` files for compressible assets (NO uncompressed `index.html`, `app.js`, or `.version`!)
    let plain_index = b"<!doctype html><html><head><title>Mainsail</title></head><body>gz-only spa</body></html>";
    let gz_index = gzip_bytes(plain_index);
    fs::write(ui_dir.join("index.html.gz"), &gz_index).unwrap();
    assert!(!ui_dir.join("index.html").exists());

    let plain_ver = b"2.18.2-hark.3\n";
    fs::write(ui_dir.join(".version.gz"), gzip_bytes(plain_ver)).unwrap();
    assert!(!ui_dir.join(".version").exists());

    // Build a >300 KiB `.gz` bundle (pseudo-random incompressible JS comment payload so `.gz` itself
    // exceeds `256 KiB` and exercises multi-chunk `sendfile(2)` + `POSIX_FADV_DONTNEED`!)
    let mut plain_js = b"export const HARK_MAINSAIL = 1;\n/*".to_vec();
    let mut rng_state = 0x9E37_79B9_7F4A_7C15u64;
    for _ in 0..(450 * 1024) {
        rng_state ^= rng_state << 13;
        rng_state ^= rng_state >> 7;
        rng_state ^= rng_state << 17;
        plain_js.push(b'A' + ((rng_state as u8) % 57));
    }
    plain_js.extend_from_slice(b"*/\n");
    let gz_js = gzip_bytes(&plain_js);
    assert!(gz_js.len() > 256 * 1024, "gz_js.len()={}", gz_js.len());
    fs::write(ui_dir.join("assets/app.js.gz"), &gz_js).unwrap();
    assert!(!ui_dir.join("assets/app.js").exists());

    // Also include an uncompressed binary font asset (`sendfile` + `Range` byte-range path)
    let raw_woff2 = b"WOFF2_BINARY_FONT_0123456789ABCDEF";
    fs::write(ui_dir.join("fonts/inter.woff2"), raw_woff2).unwrap();

    // Also write a >300 KiB G-code file in `gcodes/` to test `sendfile` + `Range` + `POSIX_FADV_DONTNEED`
    let large_gcode: Vec<u8> = "G1 X100.000 Y100.000 E0.050 F12000\n"
        .as_bytes()
        .iter()
        .copied()
        .cycle()
        .take(320 * 1024)
        .collect();
    fs::write(pdata.join("gcodes/big_plate.gcode"), &large_gcode).unwrap();

    let listener = k2raker::http::bind_reuseaddr_listener("127.0.0.1", 0).unwrap();
    let addr = listener.local_addr().unwrap();

    let mut cfg = MoonrakerConfig::default();
    cfg.server.host = "127.0.0.1".to_string();
    cfg.server.port = addr.port();
    cfg.server.ui_root = Some(ui_dir.clone());
    cfg.server.klippy_uds_address = tmp.join("nonexistent_klippy.sock");

    let router = AppRouter::new(AppOptions::for_test(pdata, cfg)).unwrap();
    let stop_pipe = StopPipe::new().unwrap();
    let stop_flag = Arc::new(AtomicBool::new(false));
    let app_srv: Arc<dyn HttpApp> = Arc::clone(&router) as Arc<dyn HttpApp>;
    let stop_srv = Arc::clone(&stop_flag);
    let stop_rfd = stop_pipe.read_fd();
    let http_thread = thread::spawn(move || {
        k2raker::http::serve_http(listener, app_srv, stop_rfd, stop_srv).unwrap();
    });

    // 1. `Accept-Encoding: gzip` on `/` (`index.html.gz`) -> `200` + `Content-Encoding: gzip` via `sendfile(2)`
    let (st_idx_gz, hdr_idx_gz, b_idx_gz) = http_raw_request(
        addr,
        b"GET / HTTP/1.1\r\nHost: localhost\r\nAccept-Encoding: gzip, deflate\r\nConnection: close\r\n\r\n",
        false,
    );
    assert_eq!(st_idx_gz, 200);
    assert_eq!(b_idx_gz, gz_index);
    assert!(hdr_idx_gz.contains("Content-Type: text/html; charset=utf-8\r\n"));
    assert!(hdr_idx_gz.contains("Content-Encoding: gzip\r\n"));
    assert!(hdr_idx_gz.contains("Vary: Accept-Encoding\r\n"));
    assert!(hdr_idx_gz.contains("Cache-Control: no-store, no-cache, must-revalidate\r\n"));
    let mut dec_idx = Vec::new();
    GzDecoder::new(&b_idx_gz[..]).read_to_end(&mut dec_idx).unwrap();
    assert_eq!(dec_idx, plain_index);

    // 2. `Accept-Encoding: gzip` on >256 KiB `/assets/app.js` -> `200` via `sendfile(2)` + `304` ETag
    let (st_js_gz, hdr_js_gz, b_js_gz) = http_raw_request(
        addr,
        b"GET /assets/app.js HTTP/1.1\r\nHost: localhost\r\nAccept-Encoding: gzip\r\nConnection: close\r\n\r\n",
        false,
    );
    assert_eq!(st_js_gz, 200);
    assert_eq!(b_js_gz, gz_js);
    assert!(hdr_js_gz.contains("Content-Type: application/javascript; charset=utf-8\r\n"));
    assert!(hdr_js_gz.contains("Content-Encoding: gzip\r\n"));
    assert!(hdr_js_gz.contains("Cache-Control: public, max-age=31536000, immutable\r\n"));
    let js_gz_etag = hdr_js_gz
        .lines()
        .find(|l| l.to_ascii_lowercase().starts_with("etag:"))
        .unwrap()
        .split_once(':')
        .unwrap()
        .1
        .trim()
        .to_string();

    let (st_js_gz_304, _, b_js_gz_304) = http_raw_request(
        addr,
        format!(
            "GET /assets/app.js HTTP/1.1\r\nHost: localhost\r\nAccept-Encoding: gzip\r\nIf-None-Match: {js_gz_etag}\r\nConnection: close\r\n\r\n"
        )
        .as_bytes(),
        false,
    );
    assert_eq!(st_js_gz_304, 304);
    assert!(b_js_gz_304.is_empty());

    // 3. NO `Accept-Encoding` (e.g. `urllib.request`, plain `curl`) -> transparent `flate2` gunzip!
    let (st_idx_raw, hdr_idx_raw, b_idx_raw) = http_raw_request(
        addr,
        b"GET / HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n",
        false,
    );
    assert_eq!(st_idx_raw, 200);
    assert_eq!(b_idx_raw, plain_index);
    assert!(hdr_idx_raw.contains("Content-Type: text/html; charset=utf-8\r\n"));
    assert!(hdr_idx_raw.contains("Vary: Accept-Encoding\r\n"));
    assert!(!hdr_idx_raw.contains("Content-Encoding: gzip"));

    // SPA route `/files` without `Accept-Encoding` -> gunzipped `index.html.gz`!
    let (st_spa_raw, hdr_spa_raw, b_spa_raw) = http_raw_request(
        addr,
        b"GET /files HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n",
        false,
    );
    assert_eq!(st_spa_raw, 200);
    assert_eq!(b_spa_raw, plain_index);
    assert!(hdr_spa_raw.contains("Cache-Control: no-store, no-cache, must-revalidate\r\n"));

    // `/.version` (`.version.gz`-only) without `Accept-Encoding` -> gunzipped version string!
    let (st_ver_raw, hdr_ver_raw, b_ver_raw) = http_raw_request(
        addr,
        b"GET /.version HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n",
        false,
    );
    assert_eq!(st_ver_raw, 200);
    assert_eq!(b_ver_raw, plain_ver);
    assert!(hdr_ver_raw.contains("Cache-Control: no-store, no-cache, must-revalidate\r\n"));

    // `/assets/app.js` without `Accept-Encoding` -> gunzipped JS + distinct uncompressed ETag + `HEAD` + `304`!
    let (st_js_raw, hdr_js_raw, b_js_raw) = http_raw_request(
        addr,
        b"GET /assets/app.js HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n",
        false,
    );
    assert_eq!(st_js_raw, 200);
    assert_eq!(b_js_raw, plain_js);
    assert!(!hdr_js_raw.contains("Content-Encoding: gzip"));
    let js_raw_etag = hdr_js_raw
        .lines()
        .find(|l| l.to_ascii_lowercase().starts_with("etag:"))
        .unwrap()
        .split_once(':')
        .unwrap()
        .1
        .trim()
        .to_string();
    assert_ne!(js_raw_etag, js_gz_etag);

    // `If-None-Match` with `js_gz_etag` when NOT accepting gzip must NOT falsely 304; `js_raw_etag` MUST 304!
    let (st_cross_etag, _, b_cross_etag) = http_raw_request(
        addr,
        format!(
            "GET /assets/app.js HTTP/1.1\r\nHost: localhost\r\nIf-None-Match: {js_gz_etag}\r\nConnection: close\r\n\r\n"
        )
        .as_bytes(),
        false,
    );
    assert_eq!(st_cross_etag, 200);
    assert_eq!(b_cross_etag.len(), plain_js.len());

    let (st_js_raw_304, _, b_js_raw_304) = http_raw_request(
        addr,
        format!(
            "GET /assets/app.js HTTP/1.1\r\nHost: localhost\r\nIf-None-Match: {js_raw_etag}\r\nConnection: close\r\n\r\n"
        )
        .as_bytes(),
        false,
    );
    assert_eq!(st_js_raw_304, 304);
    assert!(b_js_raw_304.is_empty());

    // `HEAD` on `.gz`-only `/` (both with and without `Accept-Encoding: gzip`)
    let (st_head_gz, hdr_head_gz, b_head_gz) = http_raw_request(
        addr,
        b"HEAD / HTTP/1.1\r\nHost: localhost\r\nAccept-Encoding: gzip\r\nConnection: close\r\n\r\n",
        true,
    );
    assert_eq!(st_head_gz, 200);
    assert!(b_head_gz.is_empty());
    assert!(hdr_head_gz.contains(&format!("Content-Length: {}\r\n", gz_index.len())));

    let (st_head_raw, hdr_head_raw, b_head_raw) = http_raw_request(
        addr,
        b"HEAD / HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n",
        true,
    );
    assert_eq!(st_head_raw, 200);
    assert!(b_head_raw.is_empty());
    assert!(hdr_head_raw.contains(&format!("Content-Length: {}\r\n", plain_index.len())));

    // 4. Uncompressed `fonts/inter.woff2` + >256 KiB G-code `Range` `sendfile(2)` + traversal guard
    let (st_font_rng, hdr_font_rng, b_font_rng) = http_raw_request(
        addr,
        b"GET /fonts/inter.woff2 HTTP/1.1\r\nHost: localhost\r\nRange: bytes=6-16\r\nConnection: close\r\n\r\n",
        false,
    );
    assert_eq!(st_font_rng, 206);
    assert_eq!(b_font_rng, &raw_woff2[6..=16]);
    assert!(hdr_font_rng.contains(&format!("Content-Range: bytes 6-16/{}\r\n", raw_woff2.len())));

    let (st_gc_full, _, b_gc_full) = http_raw_request(
        addr,
        b"GET /server/files/gcodes/big_plate.gcode HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n",
        false,
    );
    assert_eq!(st_gc_full, 200);
    assert_eq!(b_gc_full, large_gcode);

    let (st_gc_rng, _, b_gc_rng) = http_raw_request(
        addr,
        b"GET /server/files/gcodes/big_plate.gcode HTTP/1.1\r\nHost: localhost\r\nRange: bytes=1000-2047\r\nConnection: close\r\n\r\n",
        false,
    );
    assert_eq!(st_gc_rng, 206);
    assert_eq!(b_gc_rng, &large_gcode[1000..=2047]);

    let (st_trav, _, _) = http_raw_request(
        addr,
        b"GET /../outside.txt HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n",
        false,
    );
    assert_eq!(st_trav, 403);

    stop_flag.store(true, Ordering::SeqCst);
    stop_pipe.trigger();
    http_thread.join().unwrap();
    router.shutdown();
    let _ = fs::remove_dir_all(&tmp);
}

#[test]
fn multi_port_mainsail_spa_gzip_webcam_whep_proxy_and_uds_lanes_sync_e2e() {
    // 0. Verify library multi-call `cli_main_args` entrypoint (`args[0]` = applet name)
    assert_eq!(
        k2raker::cli_main_args(vec!["k2raker".to_string(), "--version".to_string()]),
        0
    );

    let tmp = std::env::temp_dir().join(format!("k2raker-ui-whep-e2e-{}", fastrand::u64(..)));
    let pdata = tmp.join("pdata");
    let ui_dir = tmp.join("mainsail");
    fs::create_dir_all(pdata.join("config")).unwrap();
    fs::create_dir_all(pdata.join("gcodes")).unwrap();
    fs::create_dir_all(ui_dir.join("assets")).unwrap();
    fs::create_dir_all(ui_dir.join("fonts")).unwrap();

    // Populate static Mainsail bundle + pre-compressed `.gz` asset + sentinel outside `ui_dir`
    fs::write(tmp.join("secret.txt"), b"TOP_SECRET").unwrap();
    let index_html = b"<!doctype html><html><head><title>Mainsail</title></head><body>app</body></html>";
    fs::write(ui_dir.join("index.html"), index_html).unwrap();
    fs::write(ui_dir.join("config.json"), br#"{"instancesDB":"moonraker"}"#).unwrap();
    fs::write(ui_dir.join(".version"), b"2.18.2-hark.3\n").unwrap();
    fs::write(ui_dir.join("release_info.json"), br#"{"project_name":"mainsail"}"#).unwrap();
    let raw_js = b"console.log('hark mainsail bundle');\n";
    let fake_gz_js = b"\x1f\x8b\x08\x00PRECOMPRESSED_GZIP_PAYLOAD";
    fs::write(ui_dir.join("assets/app-abc123.js"), raw_js).unwrap();
    fs::write(ui_dir.join("assets/app-abc123.js.gz"), fake_gz_js).unwrap();
    fs::write(ui_dir.join("fonts/inter.woff2"), b"WOFF2FONT").unwrap();

    // Spawn mock `k2cam` WHEP HTTP upstream on ephemeral port
    let cam_listener = TcpListener::bind("127.0.0.1:0").unwrap();
    let cam_addr = cam_listener.local_addr().unwrap();
    let cam_stop = Arc::new(AtomicBool::new(false));
    let cam_stop_srv = Arc::clone(&cam_stop);
    let cam_thread = thread::spawn(move || {
        cam_listener.set_nonblocking(true).unwrap();
        while !cam_stop_srv.load(Ordering::Acquire) {
            let (mut s, _) = match cam_listener.accept() {
                Ok(pair) => pair,
                Err(e) if e.kind() == std::io::ErrorKind::WouldBlock => {
                    thread::sleep(Duration::from_millis(5));
                    continue;
                }
                Err(_) => break,
            };
            s.set_nonblocking(false).unwrap();
            s.set_read_timeout(Some(Duration::from_secs(5))).unwrap();
            let mut raw_hdr = Vec::new();
            let mut b = [0u8; 1];
            while !raw_hdr.ends_with(b"\r\n\r\n") {
                if s.read_exact(&mut b).is_err() {
                    break;
                }
                raw_hdr.push(b[0]);
            }
            let hdr_txt = String::from_utf8_lossy(&raw_hdr).to_string();
            let mut lines = hdr_txt.lines();
            let req_line = lines.next().unwrap_or("");
            let mut parts = req_line.split_whitespace();
            let method = parts.next().unwrap_or("");
            let target = parts.next().unwrap_or("");
            let mut clen = 0usize;
            let mut x_real_ip = String::new();
            let mut if_match = String::new();
            for ln in lines {
                if let Some((k, v)) = ln.split_once(':') {
                    let lk = k.trim().to_ascii_lowercase();
                    if lk == "content-length" {
                        clen = v.trim().parse().unwrap_or(0);
                    } else if lk == "x-real-ip" {
                        x_real_ip = v.trim().to_string();
                    } else if lk == "if-match" {
                        if_match = v.trim().to_string();
                    }
                }
            }
            let mut body = vec![0u8; clen];
            if clen > 0 {
                s.read_exact(&mut body).unwrap();
            }

            let resp = match (method, target) {
                ("GET", "/") | ("GET", "/?probe=1") => {
                    let html = format!("<html>k2cam target={target} ip={x_real_ip}</html>");
                    format!(
                        "HTTP/1.1 200 OK\r\nContent-Type: text/html; charset=utf-8\r\nAccess-Control-Allow-Origin: *\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{}",
                        html.len(),
                        html
                    )
                }
                ("OPTIONS", "/whep") => {
                    "HTTP/1.1 204 No Content\r\nAccess-Control-Allow-Origin: *\r\nAccess-Control-Allow-Methods: OPTIONS, GET, POST, PATCH, DELETE\r\nConnection: close\r\n\r\n".to_string()
                }
                ("POST", "/whep") => {
                    assert_eq!(body, b"v=0\r\no=offer\r\n");
                    let ans = "v=0\r\no=answer\r\n";
                    format!(
                        "HTTP/1.1 201 Created\r\nContent-Type: application/sdp\r\nLocation: whep/7\r\nETag: \"7\"\r\nLink: <stun:stun.example.org>; rel=\"ice-server\"\r\nAccess-Control-Allow-Origin: *\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{}",
                        ans.len(),
                        ans
                    )
                }
                ("PATCH", "/whep/7") => {
                    assert_eq!(if_match, "\"7\"");
                    "HTTP/1.1 204 No Content\r\nAccess-Control-Allow-Origin: *\r\nConnection: close\r\n\r\n".to_string()
                }
                ("DELETE", "/whep/7") => {
                    "HTTP/1.1 200 OK\r\nContent-Type: text/plain\r\nContent-Length: 0\r\nConnection: close\r\n\r\n".to_string()
                }
                _ => "HTTP/1.1 404 Not Found\r\nContent-Type: text/plain\r\nContent-Length: 9\r\nConnection: close\r\n\r\nnot found".to_string(),
            };
            let _ = s.write_all(resp.as_bytes());
            let _ = s.flush();
        }
    });

    // Spawn mock Klippy UDS publishing `hark_cfs_slots` with `lanes` + `slots`
    let uds_path = tmp.join("klippy_uds");
    let klippy_listener = UnixListener::bind(&uds_path).unwrap();
    let (push_lane_tx, push_lane_rx) = std::sync::mpsc::channel::<Value>();
    let mock_klippy = thread::spawn(move || {
        let (mut stream, _) = klippy_listener.accept().unwrap();
        stream
            .set_read_timeout(Some(Duration::from_millis(30)))
            .unwrap();
        let writer = Arc::new(Mutex::new(stream.try_clone().unwrap()));
        let send_etx = |w: &Arc<Mutex<std::os::unix::net::UnixStream>>, val: &Value| {
            let mut bytes = serde_json::to_vec(val).unwrap();
            bytes.push(KLIPPY_ETX);
            let mut g = w.lock().unwrap();
            let _ = g.write_all(&bytes);
            let _ = g.flush();
        };

        let mut rx = Vec::new();
        let mut chunk = [0u8; 4096];
        loop {
            while let Ok(new_lanes) = push_lane_rx.try_recv() {
                send_etx(
                    &writer,
                    &json!({
                        "method": "process_status_update",
                        "params": {
                            "eventtime": 105.0,
                            "status": { "hark_cfs_slots": { "lanes": new_lanes } }
                        }
                    }),
                );
            }
            match stream.read(&mut chunk) {
                Ok(0) => return,
                Ok(n) => rx.extend_from_slice(&chunk[..n]),
                Err(e)
                    if e.kind() == std::io::ErrorKind::WouldBlock
                        || e.kind() == std::io::ErrorKind::TimedOut =>
                {
                    continue;
                }
                Err(_) => return,
            }
            while let Some(pos) = memchr(KLIPPY_ETX, &rx) {
                let raw: Vec<u8> = rx.drain(..=pos).collect();
                let req: Value = serde_json::from_slice(&raw[..raw.len() - 1]).unwrap();
                let id = req["id"].as_u64().unwrap();
                let method = req["method"].as_str().unwrap();
                match method {
                    "info" => send_etx(
                        &writer,
                        &json!({
                            "id": id,
                            "result": {
                                "state": "ready",
                                "state_message": "Printer is ready",
                                "hostname": "k2plus"
                            }
                        }),
                    ),
                    "gcode/subscribe_output" => {
                        send_etx(&writer, &json!({ "id": id, "result": {} }));
                    }
                    "objects/list" => send_etx(
                        &writer,
                        &json!({
                            "id": id,
                            "result": {
                                "objects": [
                                    "webhooks",
                                    "print_stats",
                                    "virtual_sdcard",
                                    "display_status",
                                    "pause_resume",
                                    "hark_cfs_slots"
                                ]
                            }
                        }),
                    ),
                    "objects/subscribe" => {
                        // Must always request `null` (all fields) on `hark_cfs_slots`!
                        assert!(req["params"]["objects"]["hark_cfs_slots"].is_null());
                        send_etx(
                            &writer,
                            &json!({
                                "id": id,
                                "result": {
                                    "eventtime": 100.0,
                                    "status": {
                                        "webhooks": { "state": "ready", "state_message": "Printer is ready" },
                                        "print_stats": { "state": "standby", "filename": "" },
                                        "virtual_sdcard": { "progress": 0.0 },
                                        "display_status": { "progress": 0.0 },
                                        "pause_resume": { "is_paused": false },
                                        "hark_cfs_slots": {
                                            "enabled": true,
                                            "slots": [{ "slot": 0, "material": "PLA" }],
                                            "lanes": {
                                                "lane1": { "lane": "0", "material": "PLA", "color": "#FFFFFF" },
                                                "lane2": { "lane": "1", "material": "PETG", "color": "#000000" }
                                            }
                                        }
                                    }
                                }
                            }),
                        );
                    }
                    _ => send_etx(&writer, &json!({ "id": id, "result": {} })),
                }
            }
        }
    });

    // Bind 3 listeners (`:api`, `:ui1`, `:ui2`) and serve them with `serve_http_multi`
    let l_api = k2raker::http::bind_reuseaddr_listener("127.0.0.1", 0).unwrap();
    let l_ui1 = k2raker::http::bind_reuseaddr_listener("127.0.0.1", 0).unwrap();
    let l_ui2 = k2raker::http::bind_reuseaddr_listener("127.0.0.1", 0).unwrap();
    let api_addr = l_api.local_addr().unwrap();
    let ui1_addr = l_ui1.local_addr().unwrap();
    let ui2_addr = l_ui2.local_addr().unwrap();

    let mut cfg = MoonrakerConfig::default();
    cfg.server.host = "127.0.0.1".to_string();
    cfg.server.port = api_addr.port();
    cfg.server.ui_ports = Some(vec![ui1_addr.port(), ui2_addr.port()]);
    cfg.server.ui_root = Some(ui_dir.clone());
    cfg.server.k2cam_upstream = cam_addr.to_string();
    cfg.server.klippy_uds_address = uds_path;
    assert_eq!(
        cfg.server.effective_listen_ports(),
        vec![api_addr.port(), ui1_addr.port(), ui2_addr.port()]
    );

    let router = AppRouter::new(AppOptions::for_test(pdata, cfg)).unwrap();
    let stop_pipe = StopPipe::new().unwrap();
    let stop_flag = Arc::new(AtomicBool::new(false));
    let app_srv: Arc<dyn HttpApp> = Arc::clone(&router) as Arc<dyn HttpApp>;
    let stop_srv = Arc::clone(&stop_flag);
    let stop_rfd = stop_pipe.read_fd();
    let http_thread = thread::spawn(move || {
        k2raker::http::serve_http_multi(vec![l_api, l_ui1, l_ui2], app_srv, stop_rfd, stop_srv)
            .unwrap();
    });

    // Wait for mock Klippy handshake (`klippy_state == "ready"`)
    let deadline = Instant::now() + Duration::from_secs(5);
    loop {
        let (st, _, b) = http_raw_request(
            ui1_addr,
            b"GET /server/info HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n",
            false,
        );
        assert_eq!(st, 200);
        let v: Value = serde_json::from_slice(&b).unwrap();
        if v["result"]["klippy_state"] == "ready" {
            break;
        }
        assert!(Instant::now() < deadline, "Klippy did not become ready");
        thread::sleep(Duration::from_millis(20));
    }

    // 1. Static Mainsail SPA on `:ui1` and `:ui2` (including from untrusted `X-Real-IP: 8.8.8.8`!)
    for target_addr in [api_addr, ui1_addr, ui2_addr] {
        let (st_root, hdr_root, b_root) = http_raw_request(
            target_addr,
            b"GET / HTTP/1.1\r\nHost: localhost\r\nX-Real-IP: 8.8.8.8\r\nConnection: close\r\n\r\n",
            false,
        );
        assert_eq!(st_root, 200);
        assert_eq!(b_root, index_html);
        assert!(hdr_root.contains("Cache-Control: no-store, no-cache, must-revalidate\r\n"));
        assert!(hdr_root.contains("Content-Type: text/html; charset=utf-8\r\n"));
    }

    // SPA navigation route without extension (`/files`, `/history`) -> `index.html` (`no-store`)
    let (st_spa, hdr_spa, b_spa) = http_raw_request(
        ui2_addr,
        b"GET /files HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n",
        false,
    );
    assert_eq!(st_spa, 200);
    assert_eq!(b_spa, index_html);
    assert!(hdr_spa.contains("Cache-Control: no-store, no-cache, must-revalidate\r\n"));

    // Metadata files (`config.json`, `.version`, `release_info.json`) -> `no-store`
    for meta_route in ["/config.json", "/.version", "/release_info.json"] {
        let (st_m, hdr_m, _) = http_raw_request(
            ui1_addr,
            format!("GET {meta_route} HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n")
                .as_bytes(),
            false,
        );
        assert_eq!(st_m, 200);
        assert!(
            hdr_m.contains("Cache-Control: no-store, no-cache, must-revalidate\r\n"),
            "route={meta_route} hdr={hdr_m}"
        );
    }

    // Pre-compressed `.gz` negotiation + immutable cache + ETag -> 304 Not Modified
    let (st_gz, hdr_gz, b_gz) = http_raw_request(
        ui1_addr,
        b"GET /assets/app-abc123.js HTTP/1.1\r\nHost: localhost\r\nAccept-Encoding: br, gzip, deflate\r\nConnection: close\r\n\r\n",
        false,
    );
    assert_eq!(st_gz, 200);
    assert_eq!(b_gz, fake_gz_js);
    assert!(hdr_gz.contains("Content-Type: application/javascript; charset=utf-8\r\n"));
    assert!(hdr_gz.contains("Content-Encoding: gzip\r\n"));
    assert!(hdr_gz.contains("Vary: Accept-Encoding\r\n"));
    assert!(hdr_gz.contains("Cache-Control: public, max-age=31536000, immutable\r\n"));
    let gz_etag = hdr_gz
        .lines()
        .find(|l| l.to_ascii_lowercase().starts_with("etag:"))
        .unwrap()
        .split_once(':')
        .unwrap()
        .1
        .trim()
        .to_string();

    let (st_304, _, b_304) = http_raw_request(
        ui1_addr,
        format!(
            "GET /assets/app-abc123.js HTTP/1.1\r\nHost: localhost\r\nAccept-Encoding: gzip\r\nIf-None-Match: {gz_etag}\r\nConnection: close\r\n\r\n"
        )
        .as_bytes(),
        false,
    );
    assert_eq!(st_304, 304);
    assert!(b_304.is_empty());

    // Without `Accept-Encoding: gzip` -> plain uncompressed JS
    let (st_plain, hdr_plain, b_plain) = http_raw_request(
        ui1_addr,
        b"GET /assets/app-abc123.js HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n",
        false,
    );
    assert_eq!(st_plain, 200);
    assert_eq!(b_plain, raw_js);
    assert!(!hdr_plain.contains("Content-Encoding: gzip"));

    // `/fonts/*` immutable + `font/woff2` MIME
    let (st_font, hdr_font, b_font) = http_raw_request(
        ui2_addr,
        b"GET /fonts/inter.woff2 HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n",
        false,
    );
    assert_eq!(st_font, 200);
    assert_eq!(b_font, b"WOFF2FONT");
    assert!(hdr_font.contains("Content-Type: font/woff2\r\n"));
    assert!(hdr_font.contains("Cache-Control: public, max-age=31536000, immutable\r\n"));

    // Missing asset with extension -> 404; path traversal attempts -> 403; untrusted API -> 401
    let (st_miss, _, _) = http_raw_request(
        ui1_addr,
        b"GET /assets/missing.js HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n",
        false,
    );
    assert_eq!(st_miss, 404);

    for bad_ui_path in [
        "/../secret.txt",
        "/..%2Fsecret.txt",
        "/assets/../../secret.txt",
        "/foo%5Cbar",
    ] {
        let (st_bad, _, _) = http_raw_request(
            ui1_addr,
            format!("GET {bad_ui_path} HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n")
                .as_bytes(),
            false,
        );
        assert_eq!(st_bad, 403, "expected 403 for {bad_ui_path}");
    }

    let (st_api_unauth, _, _) = http_raw_request(
        ui1_addr,
        b"GET /server/info HTTP/1.1\r\nHost: localhost\r\nX-Real-IP: 8.8.8.8\r\nConnection: close\r\n\r\n",
        false,
    );
    assert_eq!(st_api_unauth, 401);

    // 2. `/webcam` & `/webcam/*` reverse proxy to `k2cam` (public, prefix stripped, WHEP headers relayed)
    let (st_wc_get, _, b_wc_get) = http_raw_request(
        ui1_addr,
        b"GET /webcam/?probe=1 HTTP/1.1\r\nHost: localhost\r\nX-Real-IP: 8.8.8.8\r\nConnection: close\r\n\r\n",
        false,
    );
    assert_eq!(st_wc_get, 200);
    assert_eq!(
        String::from_utf8_lossy(&b_wc_get),
        "<html>k2cam target=/?probe=1 ip=8.8.8.8</html>"
    );

    let (st_wc_opt, _, _) = http_raw_request(
        ui2_addr,
        b"OPTIONS /webcam/whep HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n",
        false,
    );
    assert_eq!(st_wc_opt, 204);

    let sdp_offer = b"v=0\r\no=offer\r\n";
    let (st_whep_post, hdr_whep_post, b_whep_post) = http_raw_request(
        ui1_addr,
        format!(
            "POST /webcam/whep HTTP/1.1\r\nHost: localhost\r\nContent-Type: application/sdp\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{}",
            sdp_offer.len(),
            std::str::from_utf8(sdp_offer).unwrap()
        )
        .as_bytes(),
        false,
    );
    assert_eq!(st_whep_post, 201);
    assert!(hdr_whep_post.contains("Location: whep/7\r\n"));
    assert!(hdr_whep_post.contains("ETag: \"7\"\r\n"));
    assert!(hdr_whep_post.contains("Content-Type: application/sdp\r\n"));
    assert_eq!(b_whep_post, b"v=0\r\no=answer\r\n");

    let (st_whep_patch, _, _) = http_raw_request(
        ui1_addr,
        b"PATCH /webcam/whep/7 HTTP/1.1\r\nHost: localhost\r\nIf-Match: \"7\"\r\nContent-Length: 0\r\nConnection: close\r\n\r\n",
        false,
    );
    assert_eq!(st_whep_patch, 204);

    let (st_whep_del, _, _) = http_raw_request(
        ui1_addr,
        b"DELETE /webcam/whep/7 HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n",
        false,
    );
    assert_eq!(st_whep_del, 200);

    // Stop mock `k2cam` and verify `/webcam/` returns `502 Bad Gateway` cleanly
    cam_stop.store(true, Ordering::Release);
    cam_thread.join().unwrap();
    let (st_502, _, _) = http_raw_request(
        ui1_addr,
        b"GET /webcam/ HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n",
        false,
    );
    assert_eq!(st_502, 502);

    // 3. Verify initial `hark_cfs_slots.lanes` synced into `"lane_data"` over `/tmp/klippy_uds`
    //    AND live UDS `hark_cfs_slots.lanes` diff updates `"lane_data"` + broadcasts `notify_database_changed`!
    let (st_ld0, _, b_ld0) = http_raw_request(
        ui1_addr,
        b"GET /server/database/item?namespace=lane_data HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n",
        false,
    );
    assert_eq!(st_ld0, 200);
    let ld0: Value = serde_json::from_slice(&b_ld0).unwrap();
    assert_eq!(ld0["result"]["value"]["lane1"]["material"], "PLA");
    assert_eq!(ld0["result"]["value"]["lane2"]["material"], "PETG");

    // Connect WS on `:ui2/websocket`, subscribe to `hark_cfs_slots: null`, then push a lane update
    let mut ws = TcpStream::connect(ui2_addr).unwrap();
    ws.set_read_timeout(Some(Duration::from_secs(5))).unwrap();
    let ws_key = BASE64.encode(b"k2-ui2-ws-key-01");
    ws.write_all(
        format!(
            "GET /websocket HTTP/1.1\r\nHost: localhost\r\nUpgrade: websocket\r\nConnection: Upgrade\r\nSec-WebSocket-Key: {ws_key}\r\nSec-WebSocket-Version: 13\r\n\r\n"
        )
        .as_bytes(),
    )
    .unwrap();
    let mut ws_hdr = Vec::new();
    let mut wb = [0u8; 1];
    while !ws_hdr.ends_with(b"\r\n\r\n") {
        ws.read_exact(&mut wb).unwrap();
        ws_hdr.push(wb[0]);
    }
    assert!(String::from_utf8_lossy(&ws_hdr).starts_with("HTTP/1.1 101 "));

    let sub_req = br#"{"jsonrpc":"2.0","method":"printer.objects.subscribe","params":{"objects":{"hark_cfs_slots":null}},"id":1}"#;
    ws.write_all(&build_masked_ws_frame(OPCODE_TEXT, sub_req))
        .unwrap();
    let sub_resp = loop {
        let (op, pay) = read_ws_frame(&mut ws);
        assert_eq!(op, OPCODE_TEXT);
        let v: Value = serde_json::from_slice(&pay).unwrap();
        if v.get("id") == Some(&json!(1)) {
            break v;
        }
    };
    assert_eq!(
        sub_resp["result"]["status"]["hark_cfs_slots"]["slots"][0]["material"],
        "PLA"
    );

    // Push live UDS `hark_cfs_slots.lanes` update (`lane1` -> `"ASA"`)
    push_lane_tx
        .send(json!({
            "lane1": { "lane": "0", "material": "ASA", "color": "#FF0000" },
            "lane2": { "lane": "1", "material": "PETG", "color": "#000000" }
        }))
        .unwrap();

    let mut saw_db_notify = false;
    let mut saw_status_notify = false;
    while !(saw_db_notify && saw_status_notify) {
        let (op, pay) = read_ws_frame(&mut ws);
        assert_eq!(op, OPCODE_TEXT);
        let v: Value = serde_json::from_slice(&pay).unwrap();
        if v.get("method") == Some(&json!("notify_database_changed")) {
            let p0 = &v["params"][0];
            if p0["namespace"] == "lane_data" && p0["key"] == "lane1" {
                assert_eq!(p0["value"]["material"], "ASA");
                assert_eq!(p0["action"], "post");
                saw_db_notify = true;
            }
        } else if v.get("method") == Some(&json!("notify_status_update"))
            && v["params"][0]["hark_cfs_slots"]["lanes"]["lane1"]["material"] == "ASA"
        {
            saw_status_notify = true;
        }
    }

    let (st_ld1, _, b_ld1) = http_raw_request(
        api_addr,
        b"GET /server/database/item?namespace=lane_data&key=lane1 HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n",
        false,
    );
    assert_eq!(st_ld1, 200);
    let ld1: Value = serde_json::from_slice(&b_ld1).unwrap();
    assert_eq!(ld1["result"]["value"]["material"], "ASA");

    let _ = ws.write_all(&build_masked_ws_frame(OPCODE_CLOSE, &1000u16.to_be_bytes()));
    drop(ws);
    drop(push_lane_tx);

    stop_flag.store(true, Ordering::SeqCst);
    stop_pipe.trigger();
    http_thread.join().unwrap();
    router.shutdown();
    let _ = mock_klippy.join();
    let _ = fs::remove_dir_all(&tmp);
}
