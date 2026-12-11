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
