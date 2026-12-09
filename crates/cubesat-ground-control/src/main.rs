use tracing::{info, level_filters::LevelFilter};
use tracing_appender::rolling::Rotation;
use tracing_subscriber::{EnvFilter, Layer, layer::SubscriberExt};

use crate::protocol::run_quic_server;

mod protocol;

#[tokio::main]
async fn main() {
    #[allow(clippy::expect_used)]
    let file_appender = tracing_appender::rolling::Builder::new()
        .rotation(Rotation::DAILY)
        .filename_suffix("ground_control.log")
        .build("log")
        .expect("Failed to initialize rolling file appender");

    let (non_blocking_writer, _guard) = tracing_appender::non_blocking(file_appender);

    let console_filter = EnvFilter::builder()
        .with_default_directive(LevelFilter::INFO.into())
        .from_env_lossy();

    let console_layer = tracing_subscriber::fmt::layer()
        .with_writer(std::io::stdout)
        .with_filter(console_filter);

    let file_layer = tracing_subscriber::fmt::layer()
        .with_writer(non_blocking_writer)
        .with_ansi(false)
        .with_filter(LevelFilter::DEBUG);

    let subscriber = tracing_subscriber::registry()
        .with(console_layer)
        .with(file_layer);

    #[allow(clippy::expect_used)]
    tracing::subscriber::set_global_default(subscriber)
        .expect("Unable to create tracing subscriber");

    info!("Starting ground control");

    run_quic_server().await;
}
