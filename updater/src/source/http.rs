//! Shared HTTP plumbing for the network sources.
//!
//! TLS is rustls via `rustls-platform-verifier`, so certificate roots come from the
//! **OS trust store** rather than a bundled copy. That matters for a robot: roots
//! then follow Debian's security updates instead of needing a daemon release, and an
//! operator-installed CA works without a rebuild.
//!
//! Two properties everything here must have:
//!
//!  - **Bounded.** Every request has a connect timeout, and every download has a
//!    per-chunk stall timeout. A hung mirror must not hold an update open forever —
//!    but a slow one on a big artifact must not be killed by a total deadline either,
//!    which is why the timeout is per-chunk rather than overall.
//!  - **Resumable.** A dropped connection on a large artifact retries with a `Range`
//!    header instead of starting over. Robots are on domestic wifi.

use std::path::Path;
use std::time::Duration;

use futures_util::StreamExt;
use tokio::io::AsyncWriteExt;

use crate::Error;
use crate::source::ProgressSink;

/// Connect timeout. Generous enough for a slow uplink, short enough that an
/// unreachable host fails promptly.
const CONNECT_TIMEOUT: Duration = Duration::from_secs(15);

/// Whole-request timeout for small JSON/metadata fetches.
const METADATA_TIMEOUT: Duration = Duration::from_secs(30);

/// Longest gap between two chunks of a download before we call it stalled.
///
/// Deliberately not a total deadline: a legitimately slow download of a large model
/// bundle must be allowed to take as long as it takes.
const CHUNK_STALL_TIMEOUT: Duration = Duration::from_secs(60);

/// Longest wait for a download's response to *start* — the status line and headers, across
/// whatever redirects the URL takes.
///
/// The connect timeout ends when the connection is made and the stall timeout starts with the
/// body, so without this a server (or the CDN a Hub file redirects to) that accepts the request
/// and then says nothing held a download open for ever, with nothing logged.
#[cfg(not(test))]
const RESPONSE_TIMEOUT: Duration = Duration::from_secs(60);
#[cfg(test)]
const RESPONSE_TIMEOUT: Duration = Duration::from_millis(300);

/// Attempts per artifact, including the first. Retries resume via `Range`.
const DOWNLOAD_ATTEMPTS: usize = 4;

/// Whether a failure is worth retrying.
///
/// A wrong repo, tag or asset name (404) will be just as wrong in half a second, so
/// retrying only delays a clear error by the whole backoff budget. Transport errors
/// and server-side faults are the opposite: domestic wifi drops connections and
/// mirrors have bad minutes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Retry {
    Worth,
    Pointless,
}

fn classify(status: reqwest::StatusCode) -> Retry {
    match status.as_u16() {
        // Timeouts and rate limits are explicitly "come back later".
        408 | 429 => Retry::Worth,
        // Everything else in 4xx is a request we got wrong; repeating it won't help.
        400..=499 => Retry::Pointless,
        500..=599 => Retry::Worth,
        _ => Retry::Worth,
    }
}

/// Cap on a metadata response. A manifest is a few hundred bytes; anything near this
/// means we are talking to the wrong thing.
const MAX_METADATA_BYTES: u64 = 1024 * 1024;

/// Absolute ceiling on an artifact download, so a wrong URL cannot fill the eMMC
/// before the hash check gets a chance to reject it.
const MAX_ARTIFACT_BYTES: u64 = 4 * 1024 * 1024 * 1024;

pub fn user_agent() -> String {
    format!("updaterd/{}", env!("CARGO_PKG_VERSION"))
}

/// Build the shared client.
pub fn client() -> Result<reqwest::Client, Error> {
    reqwest::Client::builder()
        .user_agent(user_agent())
        .connect_timeout(CONNECT_TIMEOUT)
        // Redirects are followed, but not indefinitely: a redirect loop is a
        // misconfigured mirror, not something to chase.
        .redirect(reqwest::redirect::Policy::limited(5))
        .build()
        .map_err(|e| Error::Network(format!("could not build HTTP client: {e}")))
}

/// Fetch a small resource whole (manifests, signatures, API responses).
pub async fn get_bytes(
    client: &reqwest::Client,
    url: &str,
    accept: Option<&str>,
) -> Result<Vec<u8>, Error> {
    get_bytes_if_found(client, url, accept)
        .await?
        .ok_or_else(|| Error::Network(describe_failure(url, reqwest::StatusCode::NOT_FOUND)))
}

/// [`get_bytes`], with a 404 answered as `None` rather than an error.
///
/// For a lookup where absence is an expected answer — a tag with no release — and the caller
/// moves on to the next candidate instead of failing.
pub async fn get_bytes_if_found(
    client: &reqwest::Client,
    url: &str,
    accept: Option<&str>,
) -> Result<Option<Vec<u8>>, Error> {
    let send = |credential: Credential| {
        let mut request = client.get(url).timeout(METADATA_TIMEOUT);
        if let Some(accept) = accept {
            request = request.header(reqwest::header::ACCEPT, accept);
        }
        async move {
            authorize(request, url, credential)
                .send()
                .await
                .map_err(|e| Error::Network(format!("GET {url}: {}", describe_error(e))))
        }
    };

    let mut response = send(Credential::Any).await?;
    if rejected_hub_token(url, response.status()) {
        response = send(Credential::None).await?;
    }

    let status = response.status();
    if status == reqwest::StatusCode::NOT_FOUND {
        return Ok(None);
    }
    if !status.is_success() {
        return Err(Error::Network(describe_failure(url, status)));
    }

    if let Some(len) = response.content_length()
        && len > MAX_METADATA_BYTES
    {
        return Err(Error::Network(format!(
            "GET {url}: {len} bytes is implausibly large for metadata"
        )));
    }

    let bytes = response
        .bytes()
        .await
        .map_err(|e| Error::Network(format!("reading {url}: {}", describe_error(e))))?;

    if bytes.len() as u64 > MAX_METADATA_BYTES {
        return Err(Error::Network(format!("GET {url}: response too large")));
    }
    Ok(Some(bytes.to_vec()))
}

/// Stream a URL to `dest`, reporting progress and resuming across retries.
///
/// Returns the number of bytes written. Integrity is **not** checked here — the
/// caller verifies the hash and signature, which is the authoritative check.
/// Stream `url` to `dest`, resuming a partial file if one is there.
///
/// `accept` exists for GitHub's release-asset API, which serves the *metadata* for an asset
/// unless the request asks for `application/octet-stream`. Getting that wrong yields a JSON
/// blob written to disk with an artifact's name, which then fails its hash check — a
/// confusing way to discover a missing header.
pub async fn download_to(
    client: &reqwest::Client,
    url: &str,
    dest: &Path,
    accept: Option<&str>,
    progress: &ProgressSink,
) -> Result<u64, Error> {
    let mut last_error = None;

    for attempt in 1..=DOWNLOAD_ATTEMPTS {
        // Resume from whatever a previous attempt managed to write.
        let already = std::fs::metadata(dest).map(|m| m.len()).unwrap_or(0);
        if already > 0 {
            tracing::info!(url, already, attempt, "resuming download");
        }

        match attempt_download(client, url, dest, already, accept, progress).await {
            Ok(total) => return Ok(total),
            Err(e) => {
                let retry = e.retry;
                tracing::warn!(url, attempt, error = %e.error, ?retry, "download attempt failed");
                let error = e.error;

                if retry == Retry::Pointless {
                    // Nothing about waiting would change the answer, and a partial
                    // file from a rejected request is only misleading.
                    let _ = std::fs::remove_file(dest);
                    return Err(error);
                }

                last_error = Some(error);
                // Brief, increasing backoff: a mirror that just dropped us is often
                // fine a moment later.
                tokio::time::sleep(Duration::from_millis(500 * attempt as u64)).await;
            }
        }
    }

    Err(last_error
        .unwrap_or_else(|| Error::Network(format!("{url}: download failed with no error"))))
}

/// An error plus whether retrying it could help.
struct AttemptError {
    error: Error,
    retry: Retry,
}

impl AttemptError {
    /// Transport-level failures (reset, DNS, TLS, stall) are always worth a retry.
    fn transient(error: Error) -> Self {
        Self {
            error,
            retry: Retry::Worth,
        }
    }
}

async fn attempt_download(
    client: &reqwest::Client,
    url: &str,
    dest: &Path,
    resume_from: u64,
    accept: Option<&str>,
    progress: &ProgressSink,
) -> Result<u64, AttemptError> {
    let send = |credential: Credential| {
        let mut request = client.get(url);
        if resume_from > 0 {
            request = request.header(reqwest::header::RANGE, format!("bytes={resume_from}-"));
        }
        if let Some(accept) = accept {
            request = request.header(reqwest::header::ACCEPT, accept);
        }
        async move {
            tokio::time::timeout(RESPONSE_TIMEOUT, authorize(request, url, credential).send())
                .await
                .map_err(|_elapsed| {
                    AttemptError::transient(Error::Network(format!(
                        "GET {url}: connected, but no answer for {}s",
                        RESPONSE_TIMEOUT.as_secs()
                    )))
                })?
                .map_err(|e| {
                    AttemptError::transient(Error::Network(format!(
                        "GET {url}: {}",
                        describe_error(e)
                    )))
                })
        }
    };

    let mut response = send(Credential::Any).await?;
    if rejected_hub_token(url, response.status()) {
        response = send(Credential::None).await?;
    }

    let status = response.status();
    if !status.is_success() {
        return Err(AttemptError {
            error: Error::Network(describe_failure(url, status)),
            retry: classify(status),
        });
    }

    // A server that ignores `Range` sends 200 with the whole body; starting over is
    // correct then, and appending would corrupt the file.
    let resuming = resume_from > 0 && status == reqwest::StatusCode::PARTIAL_CONTENT;
    let start = if resuming { resume_from } else { 0 };

    let remaining = response.content_length();
    let total = remaining.map(|r| start + r);
    if let Some(total) = total
        && total > MAX_ARTIFACT_BYTES
    {
        // A ceiling breach is a publishing mistake, not a bad minute.
        return Err(AttemptError {
            error: Error::Network(format!(
                "{url}: {total} bytes exceeds the {MAX_ARTIFACT_BYTES}-byte ceiling"
            )),
            retry: Retry::Pointless,
        });
    }

    let mut file = tokio::fs::OpenOptions::new()
        .create(true)
        .write(true)
        .truncate(!resuming)
        .open(dest)
        .await
        .map_err(|e| {
            AttemptError::transient(Error::Io {
                path: dest.to_path_buf(),
                source: e,
            })
        })?;
    if resuming {
        file.seek(std::io::SeekFrom::Start(start))
            .await
            .map_err(|e| {
                AttemptError::transient(Error::Io {
                    path: dest.to_path_buf(),
                    source: e,
                })
            })?;
    }

    // Who is actually sending the bytes: a Hub file redirects to a CDN, and "the Hub stalled" and
    // "the CDN stalled" are different problems. The host only — the rest of that URL is signed.
    let served_by = response
        .url()
        .host_str()
        .filter(|host| !url.contains(*host))
        .map(|host| format!(" (served by {host})"))
        .unwrap_or_default();
    let mut written = start;
    let mut stream = response.bytes_stream();

    loop {
        // Per-chunk, so a stalled connection is caught without capping how long a
        // legitimately slow download may take.
        let next = tokio::time::timeout(CHUNK_STALL_TIMEOUT, stream.next()).await;
        let chunk = match next {
            Ok(Some(Ok(chunk))) => chunk,
            Ok(Some(Err(e))) => {
                return Err(AttemptError::transient(Error::Network(format!(
                    "reading {url}{served_by}: {}",
                    describe_error(e)
                ))));
            }
            Ok(None) => break,
            Err(_elapsed) => {
                return Err(AttemptError::transient(Error::Network(format!(
                    "{url}{served_by}: no data for {}s after {written} bytes; treating as stalled",
                    CHUNK_STALL_TIMEOUT.as_secs()
                ))));
            }
        };

        written += chunk.len() as u64;
        if written > MAX_ARTIFACT_BYTES {
            return Err(AttemptError {
                error: Error::Network(format!(
                    "{url}: exceeded the {MAX_ARTIFACT_BYTES}-byte ceiling mid-download"
                )),
                retry: Retry::Pointless,
            });
        }

        file.write_all(&chunk).await.map_err(|e| {
            AttemptError::transient(Error::Io {
                path: dest.to_path_buf(),
                source: e,
            })
        })?;

        // Send failures mean nobody is watching; never a reason to stop.
        let _ = progress.send((written, total));
    }

    file.flush().await.map_err(|e| {
        AttemptError::transient(Error::Io {
            path: dest.to_path_buf(),
            source: e,
        })
    })?;
    // The hash is read back from this file, so the data must actually be on disk.
    file.sync_data().await.map_err(|e| {
        AttemptError::transient(Error::Io {
            path: dest.to_path_buf(),
            source: e,
        })
    })?;

    if let Some(expected) = total
        && written != expected
    {
        // A truncated transfer: worth another go.
        return Err(AttemptError::transient(Error::Network(format!(
            "{url}: expected {expected} bytes, wrote {written}"
        ))));
    }

    Ok(written)
}

/// Optional token for private repos and to lift anonymous rate limits.
///
/// Read from the environment rather than config so it never lands in a file that
/// gets copied around. Only ever attached to github.com requests — sending it to a
/// redirect target would leak it.
fn github_token() -> Option<String> {
    std::env::var("GITHUB_TOKEN")
        .ok()
        .filter(|t| !t.trim().is_empty())
}

/// Where the robot's Hugging Face account credential is, once `updaterd` has said.
///
/// Unset — in every test, and in any tool that links this crate without being `updaterd` — means
/// no request ever carries it. Set once at startup from `--token`, so the simulator's credential
/// is the one used there.
static HUB_CREDENTIAL: std::sync::OnceLock<std::path::PathBuf> = std::sync::OnceLock::new();

/// Send the account credential at `path` with every request to the Hub from now on.
///
/// This is what lets `policy load` and the policy set reach a **private** repo: the account a
/// robot is signed in to is the one whose repos it can read (`remote-access-design.md` §2.4).
pub fn use_hub_credential(path: impl Into<std::path::PathBuf>) {
    let _ = HUB_CREDENTIAL.set(path.into());
}

/// The account's access token, if the robot is signed in and it has not expired.
///
/// Read on every request rather than cached, so a sign-in, a renewal or a sign-out takes effect
/// on the next fetch. An expired token is left off rather than sent: Hugging Face answers a bad
/// token with 401 even for a public repo.
fn hub_token() -> Option<String> {
    usable_token_at(HUB_CREDENTIAL.get()?)
}

fn usable_token_at(path: &Path) -> Option<String> {
    let stored = hf_robot_account::FileStore::at(path).load()?;
    (stored.expires_in() > 0 && !stored.access_token.trim().is_empty())
        .then_some(stored.access_token)
}

/// Whether `url` is the Hub itself.
///
/// By host, exactly. A file on the Hub redirects to a storage host, and the token must not follow
/// it there — reqwest drops `Authorization` on a redirect to another host, and this check is what
/// stops it being attached to one in the first place.
fn is_hub(url: &str) -> bool {
    reqwest::Url::parse(url)
        .is_ok_and(|u| u.scheme() == "https" && u.host_str() == Some("huggingface.co"))
}

/// Which credential a request may carry.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Credential {
    /// Whichever one belongs to the host: `GITHUB_TOKEN` for GitHub, the account for the Hub.
    Any,
    /// None: the second try after the Hub refused the account's token.
    None,
}

fn authorize(
    request: reqwest::RequestBuilder,
    url: &str,
    credential: Credential,
) -> reqwest::RequestBuilder {
    if credential == Credential::None {
        return request;
    }
    // Only sent to github.com; see `github_token`.
    if url.contains("github.com")
        && let Some(token) = github_token()
    {
        return request.bearer_auth(token);
    }
    if is_hub(url)
        && let Some(token) = hub_token()
    {
        return request.bearer_auth(token);
    }
    request
}

/// Whether to ask again without the account's token.
///
/// A token Hugging Face no longer accepts (revoked on huggingface.co, say, before its expiry) turns
/// every Hub request into a 401, public repos included. Without the second try, signing in could
/// stop a robot fetching its own official policy set. A repo that is really private still gets its
/// 401 on the second try, and that is the error reported.
fn rejected_hub_token(url: &str, status: reqwest::StatusCode) -> bool {
    status == reqwest::StatusCode::UNAUTHORIZED && is_hub(url) && hub_token().is_some()
}

/// Turn a status code into something diagnosable from a support ticket.
/// A request that failed before it had a status, with what caused it.
///
/// reqwest's own message stops at "error sending request", and the reason is in its sources: a
/// name that did not resolve, a refused connection, a certificate the clock puts in the future.
/// That reason is what a failed check records and `robotctl health` shows, so it has to be in the
/// text. The URL is dropped from it because every caller has already said which one.
fn describe_error(e: reqwest::Error) -> String {
    let e = e.without_url();
    let mut out = e.to_string();
    let mut cause = std::error::Error::source(&e);
    while let Some(c) = cause {
        let text = c.to_string();
        // Layers often repeat the one below them; saying it twice adds nothing.
        if !out.contains(&text) {
            out.push_str(": ");
            out.push_str(&text);
        }
        cause = c.source();
    }
    out
}

fn describe_failure(url: &str, status: reqwest::StatusCode) -> String {
    if is_hub(url) && matches!(status.as_u16(), 401 | 403) {
        let hint = if hub_token().is_some() {
            "private repo this robot's account cannot read, or rate-limited"
        } else {
            "private repo, or rate-limited — sign this robot in with `robotctl account login`?"
        };
        return format!("GET {url}: HTTP {status} ({hint})");
    }
    let hint = match status.as_u16() {
        401 | 403 => " (private repo, or rate-limited — set GITHUB_TOKEN?)",
        // GitHub answers 404 — not 403 — for a private resource the caller cannot see, so
        // as not to disclose that it exists. So the one status that most often means "you
        // need a token" was the one suggesting a typo. That cost a real debugging round
        // trip on the first board: the repo name was right and the message said it was not.
        404 => " (wrong repo, tag, or asset name? or a private repo — set GITHUB_TOKEN?)",
        429 => " (rate-limited; retry later)",
        500..=599 => " (server-side; retry later)",
        _ => "",
    };
    format!("GET {url}: HTTP {status}{hint}")
}

use tokio::io::AsyncSeekExt;

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn client_builds() {
        assert!(client().is_ok());
    }

    #[test]
    fn user_agent_identifies_us() {
        assert!(user_agent().starts_with("updaterd/"));
    }

    /// Failure messages must be actionable — "HTTP 404" alone sends someone hunting.
    ///
    /// **404 must mention the token.** GitHub answers 404, not 403, for a private resource
    /// the caller cannot see, so as not to disclose that it exists — which means the status
    /// most likely to mean "you need a token" was the one suggesting a typo. On the first
    /// real board that message sent someone checking a repository name that was correct.
    #[test]
    fn failures_carry_a_hint() {
        let msg = describe_failure("https://x/y", reqwest::StatusCode::NOT_FOUND);
        assert!(msg.contains("wrong repo"), "{msg}");
        assert!(
            msg.contains("GITHUB_TOKEN"),
            "404 must offer the token too: {msg}"
        );

        let msg = describe_failure("https://x/y", reqwest::StatusCode::FORBIDDEN);
        assert!(msg.contains("GITHUB_TOKEN"), "{msg}");
    }

    /// A request that never got a status names why. reqwest's own message is "error sending
    /// request" and nothing else, and that sentence is what a failed check recorded and
    /// `robotctl health` would have shown for every unreachable source alike.
    #[tokio::test]
    async fn a_failed_request_says_what_caused_it() {
        // A port nothing listens on: refused at once, and no network involved.
        let port = std::net::TcpListener::bind("127.0.0.1:0")
            .unwrap()
            .local_addr()
            .unwrap()
            .port();
        let url = format!("http://127.0.0.1:{port}/manifest.json");
        let msg = get_bytes(&client().unwrap(), &url, None)
            .await
            .unwrap_err()
            .to_string();
        assert!(msg.to_lowercase().contains("refused"), "{msg}");
        assert_eq!(
            msg.matches(&url).count(),
            1,
            "the URL once, not twice: {msg}"
        );
    }

    /// A server that takes the request and never answers ends the attempt, as something worth
    /// retrying. It used to hold the download — and the engine's lock — open for ever, silently:
    /// the connect timeout was already spent and the stall timeout only starts with the body.
    #[tokio::test]
    async fn a_server_that_never_answers_is_a_timeout_not_a_hang() {
        let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        let port = listener.local_addr().unwrap().port();
        // Accept, read nothing, say nothing, and keep the socket open.
        let server = tokio::spawn(async move {
            let mut held = Vec::new();
            loop {
                if let Ok((socket, _)) = listener.accept().await {
                    held.push(socket);
                }
            }
        });
        let dir = tempfile::tempdir().unwrap();
        let (progress, _drain) = tokio::sync::mpsc::unbounded_channel();
        let url = format!("http://127.0.0.1:{port}/model.rknn");
        let attempt = tokio::time::timeout(
            Duration::from_secs(10),
            attempt_download(
                &client().unwrap(),
                &url,
                &dir.path().join("model.rknn"),
                0,
                None,
                &progress,
            ),
        )
        .await
        .expect("the attempt must end on its own");
        server.abort();
        let Err(failed) = attempt else {
            panic!("a server that says nothing is not a download");
        };
        assert_eq!(failed.retry, Retry::Worth);
        let msg = failed.error.to_string();
        assert!(msg.contains("no answer"), "{msg}");
        assert!(msg.contains(&url), "{msg}");
    }

    #[test]
    fn only_the_hub_itself_gets_the_account_token() {
        assert!(is_hub(
            "https://huggingface.co/api/models/pollen-robotics/velstand_prod/tree/main"
        ));
        assert!(is_hub(
            "https://huggingface.co/org/repo/resolve/main/policy.onnx"
        ));
        // Where a file redirects to, a look-alike, and plain HTTP.
        assert!(!is_hub("https://cas-bridge.xethub.hf.co/xet-bridge-us/abc"));
        assert!(!is_hub("https://huggingface.co.example.com/api/models/x/y"));
        assert!(!is_hub("https://example.com/?u=https://huggingface.co/"));
        assert!(!is_hub("http://huggingface.co/api/models/x/y"));
    }

    #[test]
    fn an_expired_or_missing_account_token_is_not_sent() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("hf-token");
        assert_eq!(usable_token_at(&path), None);

        let now = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .unwrap()
            .as_secs() as i64;
        std::fs::write(
            &path,
            format!(
                r#"{{"access_token":"hf_live","expires_at":{}}}"#,
                now + 3600
            ),
        )
        .unwrap();
        assert_eq!(usable_token_at(&path).as_deref(), Some("hf_live"));

        std::fs::write(
            &path,
            format!(r#"{{"access_token":"hf_old","expires_at":{}}}"#, now - 1),
        )
        .unwrap();
        assert_eq!(usable_token_at(&path), None);
    }

    #[test]
    fn a_refused_hub_fetch_points_at_the_account_not_github() {
        let msg = describe_failure(
            "https://huggingface.co/api/models/o/r/tree/main",
            reqwest::StatusCode::UNAUTHORIZED,
        );
        assert!(!msg.contains("GITHUB_TOKEN"), "{msg}");
        assert!(msg.contains("robotctl account login"), "{msg}");
    }

    #[test]
    fn blank_token_is_treated_as_absent() {
        // Guards against `GITHUB_TOKEN=` in a unit file turning into `Bearer `.
        unsafe { std::env::set_var("GITHUB_TOKEN", "   ") };
        assert!(github_token().is_none());
        unsafe { std::env::remove_var("GITHUB_TOKEN") };
    }
}
