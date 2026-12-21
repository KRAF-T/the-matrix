use std::fmt;

/// Every failure of the SDK. The variants mirror the exceptions raised by the Python `match_sdk`.
#[derive(Debug)]
pub enum Error {
    /// Socket failure: connection refused or lost, timeout (Python `OSError` / `ConnectionError`).
    Io(std::io::Error),
    /// The simulator answered something the SDK cannot accept: malformed line, wrong identity,
    /// ground truth in a controller response, unknown schema (Python `ValueError` / `ConnectionError`).
    Protocol(String),
    /// The simulator refused the request (`"ok": false`), e.g. a command after the end of the match
    /// (Python `RuntimeError`).
    Simulator(String),
    /// The caller passed an invalid argument (Python `ValueError`).
    InvalidArgument(String),
    /// Wall-clock wait expired (Python `TimeoutError`).
    Timeout(String),
    /// The sensor feed stopped; the message is the original failure.
    SensorFeed(String),
    /// Image decoding or OpenCV failure (feature `vision`).
    Vision(String),
}

pub type Result<T> = std::result::Result<T, Error>;

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Error::Io(e) => write!(f, "I/O error: {e}"),
            Error::Protocol(m) => write!(f, "protocol error: {m}"),
            Error::Simulator(m) => write!(f, "simulator refused the request: {m}"),
            Error::InvalidArgument(m) => write!(f, "invalid argument: {m}"),
            Error::Timeout(m) => write!(f, "timeout: {m}"),
            Error::SensorFeed(m) => write!(f, "sensor feed stopped: {m}"),
            Error::Vision(m) => write!(f, "vision error: {m}"),
        }
    }
}

impl std::error::Error for Error {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Error::Io(e) => Some(e),
            _ => None,
        }
    }
}

impl From<std::io::Error> for Error {
    fn from(e: std::io::Error) -> Self {
        Error::Io(e)
    }
}

impl From<serde_json::Error> for Error {
    fn from(e: serde_json::Error) -> Self {
        Error::Protocol(format!("invalid JSON: {e}"))
    }
}

pub(crate) fn protocol<T>(message: impl Into<String>) -> Result<T> {
    Err(Error::Protocol(message.into()))
}
