//! Bounded latency samples with percentile summaries (same as `sensor_foundations.timing`).

use std::collections::{BTreeMap, HashMap, VecDeque};
use std::sync::{Mutex, OnceLock};
use std::time::Instant;

/// Seconds on this process's monotonic clock (origin: first call in the process).
///
/// This is the Rust counterpart of Python's `time.monotonic()` for `MatchRobot::clock_offset` and
/// `SensorCache::set_clock_offset`: both must use this function.
pub fn monotonic_s() -> f64 {
    static ORIGIN: OnceLock<Instant> = OnceLock::new();
    ORIGIN.get_or_init(Instant::now).elapsed().as_secs_f64()
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Summary {
    pub n: usize,
    pub mean: f64,
    pub p50: f64,
    pub p95: f64,
    pub p99: f64,
    pub max: f64,
}

/// Nearest-rank percentile of an already sorted slice (`q` in [0, 1]).
pub fn percentile(sorted: &[f64], q: f64) -> f64 {
    if sorted.is_empty() {
        return f64::NAN;
    }
    let index = (q * (sorted.len() - 1) as f64).round().max(0.0) as usize;
    sorted[index.min(sorted.len() - 1)]
}

pub fn summarise(values: &[f64]) -> Summary {
    let mut v: Vec<f64> = values.iter().copied().filter(|x| x.is_finite()).collect();
    v.sort_by(f64::total_cmp);
    if v.is_empty() {
        return Summary { n: 0, mean: f64::NAN, p50: f64::NAN, p95: f64::NAN, p99: f64::NAN, max: f64::NAN };
    }
    Summary {
        n: v.len(),
        mean: v.iter().sum::<f64>() / v.len() as f64,
        p50: percentile(&v, 0.50),
        p95: percentile(&v, 0.95),
        p99: percentile(&v, 0.99),
        max: v[v.len() - 1],
    }
}

/// Thread-safe named series of samples, each keeping its last `maxlen` values.
pub struct TimingStats {
    maxlen: usize,
    series: Mutex<HashMap<String, VecDeque<f64>>>,
}

impl Default for TimingStats {
    fn default() -> Self {
        Self::new(20_000)
    }
}

impl TimingStats {
    pub fn new(maxlen: usize) -> Self {
        Self { maxlen: maxlen.max(1), series: Mutex::new(HashMap::new()) }
    }

    pub fn add(&self, key: &str, value: f64) {
        let mut series = self.series.lock().unwrap_or_else(|p| p.into_inner());
        let entry = series.entry(key.to_string()).or_default();
        if entry.len() == self.maxlen {
            entry.pop_front();
        }
        entry.push_back(value);
    }

    pub fn values(&self, key: &str) -> Vec<f64> {
        let series = self.series.lock().unwrap_or_else(|p| p.into_inner());
        series.get(key).map(|v| v.iter().copied().collect()).unwrap_or_default()
    }

    pub fn summary(&self) -> BTreeMap<String, Summary> {
        let snapshot: Vec<(String, Vec<f64>)> = {
            let series = self.series.lock().unwrap_or_else(|p| p.into_inner());
            series.iter().map(|(k, v)| (k.clone(), v.iter().copied().collect())).collect()
        };
        snapshot.into_iter().map(|(k, v)| (k, summarise(&v))).collect()
    }
}
