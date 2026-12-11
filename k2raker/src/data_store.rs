//! Fixed-capacity in-memory ring buffers for Moonraker `data_store`:
//! - `gcode_store` (`server.gcode_store` / `GET /server/gcode_store`)
//! - `temperature_store` (`server.temperature_store` / `GET /server/temperature_store`)

use std::collections::VecDeque;
use std::sync::Mutex;

use rustc_hash::FxHashSet;
use serde::{Deserialize, Serialize};
use serde_json::{json, Map, Value};

use crate::config::DataStoreConfig;
use crate::unix_now_f64;

pub const DEFAULT_TEMPERATURE_STORE_SIZE: usize = 600;
pub const DEFAULT_GCODE_STORE_SIZE: usize = 1000;

/// Single console entry in `gcode_store`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct GcodeStoreEntry {
    pub message: String,
    pub time: f64,
    #[serde(rename = "type")]
    pub entry_type: String,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum TrackedField {
    Temperature,
    Target,
    Power,
    Speed,
}

impl TrackedField {
    const ALL: [TrackedField; 4] = [
        TrackedField::Temperature,
        TrackedField::Target,
        TrackedField::Power,
        TrackedField::Speed,
    ];

    fn klippy_key(self) -> &'static str {
        match self {
            TrackedField::Temperature => "temperature",
            TrackedField::Target => "target",
            TrackedField::Power => "power",
            TrackedField::Speed => "speed",
        }
    }

    fn store_plural_key(self) -> &'static str {
        match self {
            TrackedField::Temperature => "temperatures",
            TrackedField::Target => "targets",
            TrackedField::Power => "powers",
            TrackedField::Speed => "speeds",
        }
    }
}

#[derive(Debug, Clone)]
struct FieldRing {
    field: TrackedField,
    latest: Option<f64>,
    samples: VecDeque<Option<f64>>,
}

impl FieldRing {
    fn new(field: TrackedField, initial: Option<f64>, capacity: usize, seed_sample: bool) -> Self {
        let mut samples = VecDeque::with_capacity(capacity.min(1024));
        let rounded = round_opt_2(initial);
        if seed_sample && capacity > 0 {
            samples.push_back(rounded);
        }
        Self {
            field,
            latest: rounded,
            samples,
        }
    }

    fn push_sample(&mut self, val: Option<f64>, capacity: usize) {
        let rounded = round_opt_2(val);
        self.latest = rounded;
        if capacity == 0 {
            return;
        }
        if self.samples.len() >= capacity {
            self.samples.pop_front();
        }
        self.samples.push_back(rounded);
    }

    fn tick(&mut self, capacity: usize) {
        self.push_sample(self.latest, capacity);
    }
}

#[derive(Debug, Clone)]
struct SensorEntry {
    name: String,
    is_monitor: bool,
    fields: Vec<FieldRing>,
}

impl SensorEntry {
    fn apply_status(&mut self, obj: &Map<String, Value>, capacity: usize, seed_new_field: bool) {
        for tf in TrackedField::ALL {
            let Some(raw_val) = obj.get(tf.klippy_key()) else {
                continue;
            };
            let parsed = parse_opt_f64(raw_val);
            if let Some(ring) = self.fields.iter_mut().find(|r| r.field == tf) {
                ring.latest = round_opt_2(parsed);
            } else {
                self.fields
                    .push(FieldRing::new(tf, parsed, capacity, seed_new_field));
            }
        }
    }

    fn to_json(&self) -> Value {
        let mut map = Map::with_capacity(self.fields.len());
        for ring in &self.fields {
            let arr: Vec<Value> = ring
                .samples
                .iter()
                .map(|opt| match opt {
                    Some(v) => json!(*v),
                    None => Value::Null,
                })
                .collect();
            map.insert(ring.field.store_plural_key().to_string(), Value::Array(arr));
        }
        Value::Object(map)
    }
}

#[derive(Debug)]
struct DataStoreInner {
    temp_capacity: usize,
    gcode_capacity: usize,
    gcode_queue: VecDeque<GcodeStoreEntry>,
    sensors: Vec<SensorEntry>,
    explicitly_configured: bool,
}

/// Thread-safe ring-buffer store for G-code console history and 1 Hz temperature telemetry.
pub struct DataStore {
    inner: Mutex<DataStoreInner>,
}

impl Default for DataStore {
    fn default() -> Self {
        Self::new(DEFAULT_TEMPERATURE_STORE_SIZE, DEFAULT_GCODE_STORE_SIZE)
    }
}

impl DataStore {
    pub fn new(temperature_store_size: usize, gcode_store_size: usize) -> Self {
        Self {
            inner: Mutex::new(DataStoreInner {
                temp_capacity: temperature_store_size,
                gcode_capacity: gcode_store_size,
                gcode_queue: VecDeque::with_capacity(gcode_store_size.min(1024)),
                sensors: Vec::new(),
                explicitly_configured: false,
            }),
        }
    }

    pub fn from_config(cfg: &DataStoreConfig) -> Self {
        Self::new(cfg.temperature_store_size, cfg.gcode_store_size)
    }

    /// Record an outgoing G-code script as `"command"` entries in `gcode_store`.
    pub fn record_command(&self, script: &str) {
        self.record_command_at(script, unix_now_f64());
    }

    /// Record an outgoing G-code script with an explicit Unix timestamp (`f64`).
    pub fn record_command_at(&self, script: &str, time: f64) {
        let mut guard = self.inner.lock().unwrap_or_else(|e| e.into_inner());
        let cap = guard.gcode_capacity;
        if cap == 0 {
            return;
        }
        for line in script.split('\n') {
            let trimmed = line.trim();
            if trimmed.is_empty() {
                continue;
            }
            if guard.gcode_queue.len() >= cap {
                guard.gcode_queue.pop_front();
            }
            guard.gcode_queue.push_back(GcodeStoreEntry {
                message: trimmed.to_string(),
                time,
                entry_type: "command".to_string(),
            });
        }
    }

    /// Record an incoming Klippy G-code console response line (preserving `// action:prompt_*`).
    pub fn record_response(&self, line: &str) {
        self.record_response_at(line, unix_now_f64());
    }

    /// Record an incoming Klippy G-code console response line with an explicit timestamp.
    pub fn record_response_at(&self, line: &str, time: f64) {
        let mut guard = self.inner.lock().unwrap_or_else(|e| e.into_inner());
        let cap = guard.gcode_capacity;
        if cap == 0 {
            return;
        }
        if guard.gcode_queue.len() >= cap {
            guard.gcode_queue.pop_front();
        }
        guard.gcode_queue.push_back(GcodeStoreEntry {
            message: line.to_string(),
            time,
            entry_type: "response".to_string(),
        });
    }

    /// Return Moonraker API 1.4.0 `/server/gcode_store` payload: `{"gcode_store": [...]}`.
    pub fn get_gcode_store(&self, count: Option<usize>) -> Value {
        let guard = self.inner.lock().unwrap_or_else(|e| e.into_inner());
        let total = guard.gcode_queue.len();
        let skip = match count {
            Some(0) => total,
            Some(n) if n < total => total - n,
            _ => 0,
        };
        let list: Vec<Value> = guard
            .gcode_queue
            .iter()
            .skip(skip)
            .map(|entry| {
                json!({
                    "message": entry.message,
                    "time": entry.time,
                    "type": entry.entry_type,
                })
            })
            .collect();
        json!({ "gcode_store": list })
    }

    /// Configure tracked sensors & monitors on `klippy:ready` (matching Moonraker `data_store.py`).
    /// Preserves existing ring buffer history for sensors that remain active across reconnects.
    pub fn configure_sensors(
        &self,
        available_sensors: &[String],
        available_monitors: &[String],
        initial_status: &Map<String, Value>,
    ) {
        let mut guard = self.inner.lock().unwrap_or_else(|e| e.into_inner());
        let cap = guard.temp_capacity;
        let monitor_set: FxHashSet<&str> =
            available_monitors.iter().map(String::as_str).collect();

        let mut ordered_names: Vec<(&str, bool)> =
            Vec::with_capacity(available_sensors.len() + available_monitors.len());
        let mut seen: FxHashSet<&str> = FxHashSet::default();
        for s in available_sensors {
            if seen.insert(s.as_str()) {
                ordered_names.push((s.as_str(), monitor_set.contains(s.as_str())));
            }
        }
        for m in available_monitors {
            if seen.insert(m.as_str()) {
                ordered_names.push((m.as_str(), true));
            }
        }

        let mut old_sensors = std::mem::take(&mut guard.sensors);
        let mut new_sensors = Vec::with_capacity(ordered_names.len());

        for (name, is_monitor) in ordered_names {
            let status_obj = initial_status.get(name).and_then(Value::as_object);
            let reported_fields: Vec<(TrackedField, Option<f64>)> = match status_obj {
                Some(obj) => TrackedField::ALL
                    .into_iter()
                    .filter_map(|tf| obj.get(tf.klippy_key()).map(|v| (tf, parse_opt_f64(v))))
                    .collect(),
                None => Vec::new(),
            };

            if let Some(pos) = old_sensors.iter().position(|e| e.name == name) {
                let mut existing = old_sensors.remove(pos);
                existing.is_monitor = is_monitor;
                if !reported_fields.is_empty() {
                    existing
                        .fields
                        .retain(|r| reported_fields.iter().any(|(tf, _)| *tf == r.field));
                    for (tf, val) in reported_fields {
                        if let Some(ring) = existing.fields.iter_mut().find(|r| r.field == tf) {
                            ring.push_sample(val, cap);
                        } else {
                            existing.fields.push(FieldRing::new(tf, val, cap, true));
                        }
                    }
                }
                new_sensors.push(existing);
            } else {
                let mut entry = SensorEntry {
                    name: name.to_string(),
                    is_monitor,
                    fields: Vec::with_capacity(reported_fields.len()),
                };
                for (tf, val) in reported_fields {
                    entry.fields.push(FieldRing::new(tf, val, cap, true));
                }
                new_sensors.push(entry);
            }
        }

        guard.sensors = new_sensors;
        guard.explicitly_configured = true;
    }

    /// Update latest sensor values from a Klippy status diff (`objects/subscribe` / `objects/query`).
    /// In standalone mode (before `configure_sensors` is called), automatically discovers
    /// matching temperature/fan objects (`extruder*`, `heater_bed`, `heater_generic *`,
    /// `temperature_sensor *`, `temperature_fan *`, `fan`, `fan_generic *`).
    pub fn update_from_status(&self, status_diff: &Map<String, Value>) {
        let mut guard = self.inner.lock().unwrap_or_else(|e| e.into_inner());
        let cap = guard.temp_capacity;
        let auto_discover = !guard.explicitly_configured;

        for (obj_name, obj_val) in status_diff {
            let Some(obj_map) = obj_val.as_object() else {
                continue;
            };
            if let Some(entry) = guard.sensors.iter_mut().find(|s| s.name == *obj_name) {
                entry.apply_status(obj_map, cap, false);
            } else if auto_discover && is_temperature_object(obj_name) && has_tracked_field(obj_map)
            {
                let mut entry = SensorEntry {
                    name: obj_name.clone(),
                    is_monitor: false,
                    fields: Vec::new(),
                };
                entry.apply_status(obj_map, cap, false);
                guard.sensors.push(entry);
            }
        }
    }

    /// Shift all tracked sensor ring buffers by appending one 1 Hz sample of their latest values.
    pub fn tick_1hz(&self) {
        let mut guard = self.inner.lock().unwrap_or_else(|e| e.into_inner());
        let cap = guard.temp_capacity;
        for sensor in &mut guard.sensors {
            for ring in &mut sensor.fields {
                ring.tick(cap);
            }
        }
    }

    /// Return Moonraker API 1.4.0 `/server/temperature_store` payload.
    pub fn get_temperature_store(&self, include_monitors: bool) -> Value {
        let guard = self.inner.lock().unwrap_or_else(|e| e.into_inner());
        let mut out = Map::with_capacity(guard.sensors.len());
        for sensor in &guard.sensors {
            if !include_monitors && sensor.is_monitor {
                continue;
            }
            if sensor.fields.is_empty() {
                continue;
            }
            out.insert(sensor.name.clone(), sensor.to_json());
        }
        Value::Object(out)
    }

    /// Clear temperature sensors (while allowing auto-discovery again until next `configure_sensors`).
    pub fn reset_temperatures(&self) {
        let mut guard = self.inner.lock().unwrap_or_else(|e| e.into_inner());
        guard.sensors.clear();
        guard.explicitly_configured = false;
    }
}

/// Returns `true` if `name` is a Klipper heater, temperature sensor, temperature fan, or fan object.
pub fn is_temperature_object(name: &str) -> bool {
    if name == "extruder" || name == "heater_bed" || name == "fan" {
        return true;
    }
    if let Some(rest) = name.strip_prefix("extruder") {
        if !rest.is_empty() && rest.bytes().all(|b| b.is_ascii_digit()) {
            return true;
        }
    }
    name.starts_with("heater_generic ")
        || name.starts_with("temperature_sensor ")
        || name.starts_with("temperature_fan ")
        || name.starts_with("fan_generic ")
}

/// Returns `true` if `name` is a heater or temperature sensor object (for fallback when `heaters`
/// object is absent in mock Klippy environments).
pub fn is_heater_or_temp_sensor_object(name: &str) -> bool {
    if name == "extruder" || name == "heater_bed" {
        return true;
    }
    if let Some(rest) = name.strip_prefix("extruder") {
        if !rest.is_empty() && rest.bytes().all(|b| b.is_ascii_digit()) {
            return true;
        }
    }
    name.starts_with("heater_generic ")
        || name.starts_with("temperature_sensor ")
        || name.starts_with("temperature_fan ")
}

fn has_tracked_field(obj: &Map<String, Value>) -> bool {
    TrackedField::ALL
        .into_iter()
        .any(|tf| obj.contains_key(tf.klippy_key()))
}

fn parse_opt_f64(val: &Value) -> Option<f64> {
    match val {
        Value::Null => None,
        Value::Number(n) => n.as_f64().filter(|f| f.is_finite()),
        _ => None,
    }
}

fn round_opt_2(val: Option<f64>) -> Option<f64> {
    val.filter(|f| f.is_finite())
        .map(|f| (f * 100.0).round() / 100.0)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn gcode_store_ring_buffer_and_action_prompt_preservation() {
        let store = DataStore::new(10, 4);
        store.record_command_at("G28\nM104 S210", 100.0);
        store.record_response_at("ok", 100.25);
        store.record_response_at("// action:prompt_begin Pick the best PA (slot 1)", 100.5);
        store.record_response_at("// action:prompt_show", 100.75);

        // Capacity is 4, so the oldest entry ("G28") must have been evicted!
        let all = store.get_gcode_store(None);
        let arr = all["gcode_store"].as_array().unwrap();
        assert_eq!(arr.len(), 4);
        assert_eq!(arr[0]["message"], "M104 S210");
        assert_eq!(arr[0]["type"], "command");
        assert_eq!(
            arr[2]["message"],
            "// action:prompt_begin Pick the best PA (slot 1)"
        );
        assert_eq!(arr[2]["type"], "response");
        assert_eq!(arr[3]["message"], "// action:prompt_show");

        let tail2 = store.get_gcode_store(Some(2));
        let arr2 = tail2["gcode_store"].as_array().unwrap();
        assert_eq!(arr2.len(), 2);
        assert_eq!(
            arr2[0]["message"],
            "// action:prompt_begin Pick the best PA (slot 1)"
        );
        assert_eq!(arr2[1]["message"], "// action:prompt_show");

        let empty = store.get_gcode_store(Some(0));
        assert_eq!(empty["gcode_store"].as_array().unwrap().len(), 0);
    }

    #[test]
    fn temperature_store_k2_sensors_monitors_and_1hz_ring_shift() {
        let store = DataStore::new(3, 10);

        let sensors = vec![
            "extruder".to_string(),
            "heater_bed".to_string(),
            "heater_generic chamber_heater".to_string(),
            "temperature_sensor motor_x_mcu".to_string(),
            "temperature_fan exhaust".to_string(),
        ];
        let monitors = vec!["temperature_sensor aux_monitor".to_string()];

        let initial = json!({
            "extruder": {"temperature": 215.456, "target": 220.0, "power": 0.6789},
            "heater_bed": {"temperature": 59.994, "target": 60.0, "power": 0.25},
            "heater_generic chamber_heater": {"temperature": 45.1, "target": 50.0, "power": 0.8},
            "temperature_sensor motor_x_mcu": {"temperature": 38.126, "measured_max_temp": 42.0},
            "temperature_fan exhaust": {"temperature": 34.5, "target": 40.0, "speed": 0.55},
            "temperature_sensor aux_monitor": {"temperature": 25.0}
        });
        store.configure_sensors(&sensors, &monitors, initial.as_object().unwrap());

        // Update extruder and motor_x_mcu across 3 ticks (ring buffer capacity = 3)
        let diff1 = json!({
            "extruder": {"temperature": 218.2},
            "temperature_sensor motor_x_mcu": {"temperature": 39.0}
        });
        store.update_from_status(diff1.as_object().unwrap());
        store.tick_1hz();

        let diff2 = json!({
            "extruder": {"temperature": 220.01, "power": 0.42},
            "temperature_sensor motor_x_mcu": {"temperature": 39.5}
        });
        store.update_from_status(diff2.as_object().unwrap());
        store.tick_1hz();

        let diff3 = json!({
            "extruder": {"temperature": 220.0},
            "temperature_sensor motor_x_mcu": {"temperature": 40.0}
        });
        store.update_from_status(diff3.as_object().unwrap());
        store.tick_1hz();

        // Exclude monitors
        let snap_no_mon = store.get_temperature_store(false);
        assert!(snap_no_mon.get("temperature_sensor aux_monitor").is_none());
        assert_eq!(
            snap_no_mon["extruder"]["temperatures"],
            json!([218.2, 220.01, 220.0])
        );
        assert_eq!(
            snap_no_mon["extruder"]["targets"],
            json!([220.0, 220.0, 220.0])
        );
        assert_eq!(
            snap_no_mon["extruder"]["powers"],
            json!([0.68, 0.42, 0.42])
        );

        // `temperature_sensor *` MUST have ONLY `temperatures` (no `targets` or `powers`)!
        let motor_x = snap_no_mon["temperature_sensor motor_x_mcu"]
            .as_object()
            .unwrap();
        assert_eq!(motor_x.len(), 1);
        assert_eq!(motor_x["temperatures"], json!([39.0, 39.5, 40.0]));

        // `temperature_fan *` has `temperatures`, `targets`, `speeds`
        let tfan = snap_no_mon["temperature_fan exhaust"].as_object().unwrap();
        assert!(tfan.contains_key("temperatures"));
        assert!(tfan.contains_key("targets"));
        assert!(tfan.contains_key("speeds"));

        // Include monitors
        let snap_with_mon = store.get_temperature_store(true);
        assert!(snap_with_mon
            .get("temperature_sensor aux_monitor")
            .is_some());
    }

    #[test]
    fn standalone_auto_discovery_includes_fans_and_sensors() {
        let store = DataStore::new(4, 10);
        let diff = json!({
            "extruder": {"temperature": 200.0, "target": 200.0, "power": 0.5},
            "temperature_sensor motor_z1_mcu": {"temperature": 33.3},
            "fan": {"speed": 0.75},
            "fan_generic auxiliary_fan": {"speed": 1.0},
            "toolhead": {"position": [0.0, 0.0, 0.0, 0.0]}
        });
        store.update_from_status(diff.as_object().unwrap());
        store.tick_1hz();

        let snap = store.get_temperature_store(false);
        assert_eq!(snap["extruder"]["temperatures"], json!([200.0]));
        assert_eq!(
            snap["temperature_sensor motor_z1_mcu"]["temperatures"],
            json!([33.3])
        );
        assert_eq!(snap["fan"]["speeds"], json!([0.75]));
        assert_eq!(snap["fan_generic auxiliary_fan"]["speeds"], json!([1.0]));
        assert!(snap.get("toolhead").is_none());
    }
}
