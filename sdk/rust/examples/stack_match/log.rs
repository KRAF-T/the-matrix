//! Structured JSONL decision log (port of `autonomy/recording.JsonlLog`); disabled without `--log`.

use std::fs::File;
use std::io::{BufWriter, Write};
use std::path::Path;
use std::sync::{Arc, Mutex};
use std::time::Instant;

use serde_json::{Map, Value};

type Sink = Arc<Mutex<(BufWriter<File>, Instant)>>;

#[derive(Clone, Default)]
pub struct Log {
    inner: Option<Sink>,
}

fn clean(v: Value) -> Value {
    match v {
        Value::Number(_) | Value::Null | Value::Bool(_) | Value::String(_) => v,
        Value::Array(a) => Value::Array(a.into_iter().map(clean).collect()),
        Value::Object(o) => Value::Object(o.into_iter().map(|(k, v)| (k, clean(v))).collect()),
    }
}

impl Log {
    pub fn to_file(path: &Path) -> std::io::Result<Self> {
        if let Some(parent) = path.parent() {
            std::fs::create_dir_all(parent)?;
        }
        Ok(Self { inner: Some(Arc::new(Mutex::new((BufWriter::new(File::create(path)?), Instant::now())))) })
    }

    pub fn enabled(&self) -> bool {
        self.inner.is_some()
    }

    /// One record; non-finite floats are already written as `null` by serde_json.
    pub fn event(&self, kind: &str, values: Value) {
        let Some(inner) = &self.inner else { return };
        let mut obj = match clean(values) {
            Value::Object(o) => o,
            other => Map::from_iter([("value".to_string(), other)]),
        };
        if let Some(k) = obj.remove("kind") {
            obj.insert("type".into(), k);
        }
        obj.insert("kind".into(), Value::from(kind));
        let mut guard = inner.lock().unwrap_or_else(|p| p.into_inner());
        let wall = guard.1.elapsed().as_secs_f64();
        obj.entry("wall").or_insert(Value::from(wall));
        let _ = writeln!(guard.0, "{}", Value::Object(obj));
    }

    pub fn flush(&self) {
        if let Some(inner) = &self.inner {
            let _ = inner.lock().unwrap_or_else(|p| p.into_inner()).0.flush();
        }
    }
}
