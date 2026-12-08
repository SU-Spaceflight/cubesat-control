use std::net::{IpAddr, Ipv4Addr, SocketAddr};
use std::sync::Arc;

use anyhow::{Context, Result};
use quinn::crypto::rustls::QuicServerConfig;
use quinn::{Connection, Endpoint, RecvStream, ServerConfig};
use rustls::pki_types::{CertificateDer, PrivateKeyDer};
use tracing::{debug, error, info, level_filters::LevelFilter, warn};
use tracing_appender::rolling::Rotation;
use tracing_subscriber::{EnvFilter, Layer, layer::SubscriberExt};

const LISTEN_PORT: u16 = 5000;
const SERVER_NAME: &str = "cubesat-gcs";
const MAX_CHUNK_BYTES: usize = 64 * 1024;
const ALPN_PROTOCOL: &[u8] = b"cubesat-gcs";

fn build_server_config() -> Result<ServerConfig> {
    let _ = rustls::crypto::ring::default_provider().install_default();

    let rcgen::CertifiedKey { cert, key_pair } =
        rcgen::generate_simple_self_signed(vec![SERVER_NAME.to_string(), "localhost".to_string()])
            .context("Failed to generate self-signed certificate")?;

    let cert_der = CertificateDer::from(cert.der().to_vec());
    let key_der = PrivateKeyDer::try_from(key_pair.serialize_der())
        .map_err(|e| anyhow::anyhow!("Invalid private key DER: {e}"))?;

    let mut server_crypto = rustls::ServerConfig::builder()
        .with_no_client_auth()
        .with_single_cert(vec![cert_der], key_der)
        .context("Failed to create rustls ServerConfig")?;

    server_crypto.alpn_protocols = vec![ALPN_PROTOCOL.to_vec()];

    let quic_crypto = Arc::new(
        QuicServerConfig::try_from(server_crypto).context("Failed to create QuicServerConfig")?,
    );

    Ok(ServerConfig::with_crypto(quic_crypto))
}

async fn recv_uni_stream(peer: SocketAddr, stream_id: quinn::StreamId, mut recv: RecvStream) {
    let mut buf = vec![0u8; MAX_CHUNK_BYTES];

    #[allow(clippy::indexing_slicing)]
    loop {
        match recv.read(&mut buf).await {
            Ok(Some(n)) => {
                debug!(
                    "Received {n} bytes from {peer} on uni stream {stream_id}: {:02x?}",
                    &buf[..n]
                );
                info!(
                    "Telemetry chunk from {peer} (stream {stream_id}): {n} bytes | lossy_utf8={:?}",
                    String::from_utf8_lossy(&buf[..n])
                );
            }
            Ok(None) => {
                info!("Unidirectional stream {stream_id} from {peer} finished cleanly.");
                break;
            }
            Err(e) => {
                warn!("Error reading unidirectional stream {stream_id} from {peer}: {e}");
                break;
            }
        }
    }
}

async fn handle_connection(conn: Connection) {
    let peer = conn.remote_address();
    info!("Accepted QUIC connection from {peer}");

    loop {
        tokio::select! {
            stream_res = conn.accept_uni() => {
                match stream_res {
                    Ok(recv) => {
                        let stream_id = recv.id();
                        info!("Accepted unidirectional stream {stream_id} from {peer}");
                        tokio::spawn(recv_uni_stream(peer, stream_id, recv));
                    }
                    Err(e) => {
                        warn!("accept_uni() ended for {peer}: {e}");
                        break;
                    }
                }
            }
            reason = conn.closed() => {
                info!("Connection from {peer} closed: {reason}");
                break;
            }
        }
    }
}

async fn run_quic_server() {
    let bind_addr = SocketAddr::new(IpAddr::V4(Ipv4Addr::UNSPECIFIED), LISTEN_PORT);

    let server_config = match build_server_config() {
        Ok(cfg) => cfg,
        Err(e) => {
            error!("Failed to build QUIC server config: {e:#}");
            return;
        }
    };

    let endpoint = match Endpoint::server(server_config, bind_addr) {
        Ok(ep) => ep,
        Err(e) => {
            error!("Failed to bind QUIC server endpoint on {bind_addr}: {e}");
            return;
        }
    };

    info!("QUIC server listening on {bind_addr}");

    while let Some(incoming) = endpoint.accept().await {
        tokio::spawn(async move {
            match incoming.await {
                Ok(conn) => handle_connection(conn).await,
                Err(e) => warn!("Incoming QUIC handshake failed: {e}"),
            }
        });
    }

    info!("QUIC server endpoint closed.");
}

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
