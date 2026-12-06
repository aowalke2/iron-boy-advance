use std::fs::OpenOptions;
use tracing_appender::non_blocking::WorkerGuard;
use tracing_subscriber::{EnvFilter, Layer, fmt, layer::SubscriberExt, util::SubscriberInitExt};

pub(crate) fn initialize_logger(debug: bool) -> Option<WorkerGuard> {
    let log_file = match OpenOptions::new()
        .create(true)
        .write(true)
        .truncate(true)
        .open("ironboyadvance.log")
    {
        Ok(file) => file,
        Err(error) => {
            eprintln!("failed to create log file: {error}");
            return None;
        }
    };

    let (non_blocking, guard) = tracing_appender::non_blocking(log_file);
    let default_level = match debug {
        true => "warn,ironboyadvance=debug,desktop=debug",
        false => "warn",
    };

    tracing_subscriber::registry()
        .with(
            fmt::layer()
                .with_writer(non_blocking)
                .with_ansi(false)
                .without_time()
                .with_target(false)
                .with_filter(EnvFilter::try_from_default_env().unwrap_or_else(|_| EnvFilter::new(default_level))),
        )
        .init();

    Some(guard)
}
