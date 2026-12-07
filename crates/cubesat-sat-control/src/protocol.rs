//! Telemetry and command transport over QUIC using `quinn` and `postcard`.

use std::net::{IpAddr, SocketAddr};
use std::sync::Arc;
use std::time::Duration;

use anyhow::{Context, Result, bail};
use cubesat_protocol::{CommandEnvelope, GimbalCommands, TelemetryEnvelope};
use quinn::{ClientConfig, Connection, Endpoint, TransportConfig};
use rustls::pki_types::{CertificateDer, ServerName, UnixTime};
use serde::{Deserialize, Serialize};
use tokio::sync::mpsc;
use tokio::time::sleep;
use tracing::{debug, error, info, warn};

use crate::arbiter::LocalCommand;
use crate::config::NetworkConfig;

const MAX_FRAME_BYTES: usize = 64 * 1024;

#[derive(Debug)]
struct SkipServerVerification(Arc<rustls::crypto::CryptoProvider>);

impl SkipServerVerification {
    fn new() -> Self {
        Self(Arc::new(rustls::crypto::ring::default_provider()))
    }
}

impl rustls::client::danger::ServerCertVerifier for SkipServerVerification {
    fn verify_server_cert(
        &self,
        _end_entity: &CertificateDer<'_>,
        _intermediates: &[CertificateDer<'_>],
        _server_name: &ServerName<'_>,
        _ocsp_response: &[u8],
        _now: UnixTime,
    ) -> std::result::Result<rustls::client::danger::ServerCertVerified, rustls::Error> {
        Ok(rustls::client::danger::ServerCertVerified::assertion())
    }

    fn verify_tls12_signature(
        &self,
        _message: &[u8],
        _cert: &CertificateDer<'_>,
        _dss: &rustls::DigitallySignedStruct,
    ) -> std::result::Result<rustls::client::danger::HandshakeSignatureValid, rustls::Error> {
        Ok(rustls::client::danger::HandshakeSignatureValid::assertion())
    }

    fn verify_tls13_signature(
        &self,
        _message: &[u8],
        _cert: &CertificateDer<'_>,
        _dss: &rustls::DigitallySignedStruct,
    ) -> std::result::Result<rustls::client::danger::HandshakeSignatureValid, rustls::Error> {
        Ok(rustls::client::danger::HandshakeSignatureValid::assertion())
    }

    fn supported_verify_schemes(&self) -> Vec<rustls::SignatureScheme> {
        self.0.signature_verification_algorithms.supported_schemes()
    }
}

fn build_client_config() -> Result<ClientConfig> {
    let mut crypto = rustls::ClientConfig::builder_with_provider(Arc::new(
        rustls::crypto::ring::default_provider(),
    ))
    .with_protocol_versions(&[&rustls::version::TLS13])
    .context("Failed to configure TLS 1.3")?
    .dangerous()
    .with_custom_certificate_verifier(Arc::new(SkipServerVerification::new()))
    .with_no_client_auth();

    crypto.alpn_protocols = vec![b"cubesat-gcs".to_vec()];

    let mut transport = TransportConfig::default();
    transport.keep_alive_interval(Some(Duration::from_secs(3)));
    transport.max_idle_timeout(Some(Duration::from_secs(12).try_into()?));

    let mut client_cfg = ClientConfig::new(Arc::new(
        quinn::crypto::rustls::QuicClientConfig::try_from(crypto)?,
    ));
    client_cfg.transport_config(Arc::new(transport));
    Ok(client_cfg)
}

async fn write_frame<T: Serialize + Sync>(send: &mut quinn::SendStream, msg: &T) -> Result<()> {
    let payload = postcard::to_allocvec(msg).context("Failed to serialize postcard frame")?;
    let len: u32 = payload
        .len()
        .try_into()
        .context("Postcard frame exceeded u32 length")?;

    send.write_all(&len.to_be_bytes()).await?;
    send.write_all(&payload).await?;
    Ok(())
}

async fn read_frame<T: for<'de> Deserialize<'de>>(
    recv: &mut quinn::RecvStream,
) -> Result<Option<T>> {
    let mut len_buf = [0u8; 4];
    match recv.read_exact(&mut len_buf).await {
        Ok(()) => {}
        Err(quinn::ReadExactError::FinishedEarly(_)) => return Ok(None),
        Err(e) => return Err(e.into()),
    }

    let len = usize::try_from(u32::from_be_bytes(len_buf)).unwrap_or(usize::MAX);
    if len > MAX_FRAME_BYTES {
        bail!("Incoming postcard frame too large: {len} bytes");
    }

    let mut buf = vec![0u8; len];
    recv.read_exact(&mut buf).await?;
    let decoded =
        postcard::from_bytes::<T>(&buf).context("Failed to deserialize postcard frame")?;
    Ok(Some(decoded))
}

async fn listen_uni_commands(
    conn: Connection,
    command_tx: mpsc::Sender<LocalCommand>,
) -> Result<()> {
    loop {
        let mut recv = conn.accept_uni().await?;
        let tx = command_tx.clone();
        tokio::spawn(async move {
            loop {
                match read_frame::<CommandEnvelope>(&mut recv).await {
                    Ok(Some(cmd)) => handle_command(cmd, &tx).await,
                    Ok(None) => break,
                    Err(e) => {
                        warn!("Command stream read error: {e}");
                        break;
                    }
                }
            }
        });
    }
}

pub async fn run_quic_client(
    mut telemetry_rx: mpsc::Receiver<TelemetryEnvelope>,
    command_tx: mpsc::Sender<LocalCommand>,
    network_config: NetworkConfig,
) {
    let reconnect_delay = Duration::from_secs(3);

    let remote_ip: IpAddr = match network_config.ground_station_ip.parse() {
        Ok(ip) => ip,
        Err(e) => {
            error!(
                "Invalid ground_station_ip '{}': {e}",
                network_config.ground_station_ip
            );
            return;
        }
    };
    let remote_addr = SocketAddr::new(remote_ip, network_config.telemetry_port);

    let bind_addr = if remote_addr.is_ipv6() {
        SocketAddr::from((std::net::Ipv6Addr::UNSPECIFIED, 0))
    } else {
        SocketAddr::from((std::net::Ipv4Addr::UNSPECIFIED, 0))
    };

    let mut endpoint = match Endpoint::client(bind_addr) {
        Ok(ep) => ep,
        Err(e) => {
            error!("Failed to bind QUIC client endpoint on {bind_addr}: {e}");
            return;
        }
    };

    let client_cfg = match build_client_config() {
        Ok(cfg) => cfg,
        Err(e) => {
            error!("Failed to build QUIC client config: {e}");
            return;
        }
    };
    endpoint.set_default_client_config(client_cfg);

    loop {
        info!("Attempting QUIC connection to GCS at {remote_addr}");

        let connecting = match endpoint.connect(remote_addr, "cubesat-gcs") {
            Ok(c) => c,
            Err(e) => {
                warn!("Failed to start QUIC handshake to {remote_addr}: {e}. Retrying...");
                sleep(reconnect_delay).await;
                continue;
            }
        };

        let conn = match connecting.await {
            Ok(c) => c,
            Err(e) => {
                warn!("QUIC connection failed: {e}. Retrying in {reconnect_delay:?}");
                sleep(reconnect_delay).await;
                continue;
            }
        };

        info!("Connected to GCS via QUIC!");

        let mut telemetry_stream = match conn.open_uni().await {
            Ok(s) => s,
            Err(e) => {
                warn!("Failed to open unidirectional telemetry stream: {e}");
                conn.close(1u32.into(), b"stream open failed");
                sleep(reconnect_delay).await;
                continue;
            }
        };

        let cmd_conn = conn.clone();
        let cmd_tx = command_tx.clone();
        let mut cmd_listener =
            tokio::spawn(async move { listen_uni_commands(cmd_conn, cmd_tx).await });

        loop {
            tokio::select! {
                telemetry_opt = telemetry_rx.recv() => {
                    if let Some(telemetry) = telemetry_opt {
                        if let Err(e) = write_frame(&mut telemetry_stream, &telemetry).await {
                            warn!("Failed to send telemetry over QUIC: {e}");
                            break;
                        }
                    } else {
                        warn!("Internal telemetry channel closed. Shutting down QUIC client.");
                        let _ = telemetry_stream.finish();
                        conn.close(0u32.into(), b"shutdown");
                        cmd_listener.abort();
                        return;
                    }
                }

                res = &mut cmd_listener => {
                    match res {
                        Ok(Ok(())) => warn!("Command stream listener exited cleanly."),
                        Ok(Err(e)) => warn!("Command stream listener error: {e}"),
                        Err(e) => warn!("Command stream listener task joined with error: {e}"),
                    }
                    break;
                }

                reason = conn.closed() => {
                    warn!("QUIC connection closed: {reason}");
                    break;
                }
            }
        }

        cmd_listener.abort();
        sleep(reconnect_delay).await;
    }
}

pub async fn handle_command(command: CommandEnvelope, arbiter_tx: &mpsc::Sender<LocalCommand>) {
    match command {
        CommandEnvelope::Gimbal(GimbalCommands::ManualOverride { pan, tilt }) => {
            if let Err(e) = arbiter_tx
                .send(LocalCommand::ManualOverride { pan, tilt })
                .await
            {
                error!("Failed to forward manual override to Arbiter: {e}");
            } else {
                debug!("Forwarded Manual Override ({pan:.1}, {tilt:.1}) to Arbiter");
            }
        }
        CommandEnvelope::Gimbal(GimbalCommands::SetTrackingMode(enabled)) => {
            if let Err(e) = arbiter_tx
                .send(LocalCommand::SetTrackingMode(enabled))
                .await
            {
                error!("Failed to forward tracking mode to Arbiter: {e}");
            } else {
                info!("Forwarded Tracking Mode toggle ({enabled}) to Arbiter");
            }
        }
        other => {
            debug!("Received command:\n\t{other:#?}");
        }
    }
}
