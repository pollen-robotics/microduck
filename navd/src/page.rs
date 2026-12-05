//! Navette's status page on `127.0.0.1:[nav] page_port`: the page Navette serves on its other
//! robots (`navette_runtime::page`, answered by the runtime itself), plus one thing of the duck's:
//! while navigation is `off` there is no runtime, so `/` says so and offers to switch it on.
//!
//! Loopback only: the page has no authentication (Navette's rule: no CORS, JSON-only POSTs), so it
//! is reached through `ssh -N -L 8090:localhost:8090 microduck@<duck>`, never from the network.

use std::net::{Ipv4Addr, SocketAddr};
use std::sync::Arc;

use axum::Router;
use axum::body::Bytes;
use axum::http::{HeaderMap, HeaderValue, Method, StatusCode, Uri, header};
use axum::response::{IntoResponse, Response};
use duck_ipc_proto as proto;
use navette_runtime::page;

use crate::session::Session;

/// Shown while there is no runtime: the way to switch it on from here.
const OFF_PAGE: &str = r#"<!doctype html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>navd</title>
<style>body{font-family:system-ui,sans-serif;margin:2em;max-width:36em}button{font-size:1.2em;padding:.5em 1em}
#why{color:#a00}</style></head><body>
<h1>Navigation is off</h1>
<p>navd is running, Navette's runtime is not: no floor model, the head left alone.</p>
<p id="why">__WHY__</p>
<p><button onclick="on()">Switch on (watch)</button></p>
<p>The legs do not move until START on the page that follows. <code>robotctl nav mode off</code> switches it off again.</p>
<script>
async function on(){
  document.querySelector('button').disabled=true;
  document.querySelector('#why').textContent='opening the duck…';
  const r=await fetch('/navd/on',{method:'POST',headers:{'Content-Type':'application/json'},body:'{}'});
  const j=await r.json();
  if(j.ok){location.reload()}else{document.querySelector('#why').textContent=j.status;document.querySelector('button').disabled=false}
}
</script></body></html>"#;

pub fn spawn(session: Arc<Session>, port: u16) {
    let app = Router::new().fallback(move |method, uri, headers, body| {
        handle(session.clone(), method, uri, headers, body)
    });
    tokio::spawn(async move {
        let addr = SocketAddr::from((Ipv4Addr::LOCALHOST, port));
        let listener = match tokio::net::TcpListener::bind(addr).await {
            Ok(l) => l,
            Err(e) => {
                tracing::warn!(error = %e, %addr, "no status page");
                return;
            }
        };
        tracing::info!(%addr, "status page (ssh -L {port}:localhost:{port} to reach it)");
        if let Err(e) = axum::serve(listener, app).await {
            tracing::warn!(error = %e, "status page stopped");
        }
    });
}

async fn handle(
    session: Arc<Session>,
    method: Method,
    uri: Uri,
    headers: HeaderMap,
    body: Bytes,
) -> Response {
    let path = uri.path().to_owned();
    let content_type = headers
        .get(header::CONTENT_TYPE)
        .and_then(|v| v.to_str().ok())
        .map(str::to_owned);
    let json = content_type.as_deref().is_some_and(|c| {
        c.split(';')
            .next()
            .is_some_and(|m| m.trim() == "application/json")
    });
    if method == Method::POST && path == "/navd/on" {
        if !json {
            return (
                StatusCode::UNSUPPORTED_MEDIA_TYPE,
                "Content-Type: application/json",
            )
                .into_response();
        }
        let r = tokio::task::spawn_blocking(move || session.set_mode(proto::NavMode::Watch)).await;
        let (ok, status) = match r {
            Ok(Ok(())) => (true, "on".to_owned()),
            Ok(Err(e)) => (false, e),
            Err(e) => (false, e.to_string()),
        };
        return axum::Json(serde_json::json!({"ok": ok, "status": status})).into_response();
    }
    let Some(handle) = session.handle() else {
        if method == Method::GET && path == "/" {
            let why = session.why().unwrap_or_default();
            let html = OFF_PAGE.replace("__WHY__", &escape(&why));
            return (
                [(header::CACHE_CONTROL, "no-store")],
                axum::response::Html(html),
            )
                .into_response();
        }
        return (StatusCode::SERVICE_UNAVAILABLE, "navigation is off").into_response();
    };
    if method == Method::POST && path == "/api/start" {
        // A run started here is on the page's dead-man, not navd's heartbeat.
        session.page_started();
    }
    let r = tokio::task::spawn_blocking(move || {
        handle.serve(&page::Request {
            method: method.as_str(),
            path: &path,
            content_type: content_type.as_deref(),
            body: &body,
        })
    })
    .await;
    let r = match r {
        Ok(r) => r,
        Err(e) => return (StatusCode::INTERNAL_SERVER_ERROR, e.to_string()).into_response(),
    };
    let mut out = Response::new(axum::body::Body::from(r.body.clone()));
    *out.status_mut() = StatusCode::from_u16(r.status).unwrap_or(StatusCode::INTERNAL_SERVER_ERROR);
    for (k, v) in r.headers() {
        if let (Ok(k), Ok(v)) = (header::HeaderName::try_from(k), HeaderValue::from_str(v)) {
            out.headers_mut().insert(k, v);
        }
    }
    out
}

fn escape(s: &str) -> String {
    s.replace('&', "&amp;")
        .replace('<', "&lt;")
        .replace('>', "&gt;")
}
