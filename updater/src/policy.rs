//! The official policy set: what is installed, what the Hub offers, and moving between them.
//!
//! **Why this is in `updaterd` at all.** It is not an update in the component sense — there is no
//! manifest, no signature, no health gate and no rollback, because a policy is not a binary
//! (`docs/design/policy-channel-design.md` §2). What it needs is a network stack and root, and
//! this is the daemon that has both: `robotd` has neither by design, and `robotctl` must not link
//! an HTTP client because it is the tool that has to work when everything else is broken.
//!
//! **Why it exists.** A board installs its set from a pin that ships inside the daemon release
//! (`scripts/seed-policies.sh`), which makes the pin a *minimum* rather than a ceiling: without
//! something to move past it, a retrained gait would still need a daemon release to reach a
//! robot, which is the thing the whole channel was meant to stop. This is that something.
//!
//! The layout is the seeder's, and deliberately: `releases/<name>/` beside a `current` symlink,
//! swapped by rename. So a set installed here and a set installed by the seeder are the same
//! kind of thing, and each carries a `.source` record saying where it came from — which is how
//! [`check`] knows what repo to ask without anyone configuring it twice.

use std::path::{Path, PathBuf};

use crate::Error;
use crate::source::http;

/// Where the sets live. Matches `robotd_params::POLICY_DIR`'s parent and the seeder's default.
pub const POLICY_ROOT: &str = "/opt/robot/policies";

// The detectors live under `robotd_params::DETECTOR_ROOT`, one directory each
// (`DetectorKind::root`) with the same layout as the policies, so [`check`], [`install_set`] and
// the seeder's rules apply unchanged. A detector's repo carries no manifest — its file names are
// fixed (`DetectorKind::files`) — so that list is the download list.
//
// The duck's model repo shares its name with the dataset repo. Everything here addresses the model
// (`resolve/` without a `datasets/` prefix, `api/models/`), so the shared name cannot cross.

/// Where a set's file list comes from, and which repo when nothing is installed to say.
#[derive(Debug, Clone, Copy)]
pub enum Contents<'a> {
    /// The revision's `manifest.json`, falling back to what the installed set holds — the
    /// official policy set, whose list can grow with a tag.
    Manifest,
    /// A fixed list, from a fixed repo — a detector, whose two files have fixed names and no
    /// manifest. The repo is the table's (`DetectorKind::repo`), used only when nothing is
    /// installed: an installed set's own `.source` is what it is updated from, so a board
    /// pointed at a fork stays on the fork — unless that repo is one of `superseded`, the repos
    /// the table's model moved away from (`DetectorKind::superseded`): such a set is ours, and
    /// moves to `repo`.
    Fixed {
        files: &'a [String],
        repo: &'a str,
        superseded: &'a [&'a str],
    },
}

/// What [`install_set`] did.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Installed {
    /// The revision now live.
    pub version: String,
    /// The one it replaced; `None` when it was already live, or nothing was.
    pub previous: Option<String>,
    /// Nothing was installed before: the directory was created by this install.
    pub first: bool,
}

impl Installed {
    /// Whether `current` moved — what decides whether the daemon that reads it must restart.
    pub fn changed(&self) -> bool {
        self.first || self.previous.is_some()
    }
}

/// The provenance record the seeder writes beside a set.
const SOURCE_FILE: &str = ".source";

/// What a set says about itself, installed beside the policies it describes. `robotd` reads it
/// from `<current>/` to know which of them are skills.
const MANIFEST_FILE: &str = "manifest.json";

/// How many `manifest.json` requests a search has in flight at once.
///
/// Six is a compromise with a shared address: Hugging Face rate-limits by IP, and the IP belongs
/// to whoever else is on that network — a 429 earned by a search is paid for by somebody's browser
/// and somebody's `git push`. Sequential would be politer and would spend a reply budget on
/// latency; twenty-five at once would be the fan-out that earns the 429.
const MANIFESTS_AT_ONCE: usize = 6;

/// How long a search waits for descriptions before answering with what it has.
///
/// The hits are the answer and the descriptions are what makes them readable, so this is chosen
/// against the *reply* budget rather than against the Hub: a client gives `policy.search` 60
/// seconds, the search itself has already spent one request, and a list that arrives late is worse
/// than a list where the last few lines say nothing. Whatever has landed by then is kept.
const DESCRIBE_BUDGET: std::time::Duration = std::time::Duration::from_secs(8);

/// How much of a publisher's description a listing carries.
///
/// Long enough for the ones published so far — the longest is a little over a hundred characters —
/// and short enough that a line stays a line. What is cut is visible as an ellipsis rather than
/// silent, so a reader knows to go and look at the repo.
const DESCRIPTION_LIMIT: usize = 200;

/// Sets installed from here are named for their revision, and the prefix marks them as *ours* —
/// the seeder uses the same one, and both refuse to disturb a `current` that has neither.
const SET_PREFIX: &str = "seed-";

/// What a policy set records about where it came from.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Source {
    pub repo: String,
    pub version: String,
}

impl Source {
    /// Parse the `key=value` file the seeder writes. Unknown keys are ignored, because a set
    /// installed by a newer tool must not be unreadable to an older daemon.
    pub fn parse(text: &str) -> Option<Self> {
        let mut repo = None;
        let mut version = None;
        for line in text.lines() {
            match line.split_once('=') {
                Some(("repo", v)) => repo = Some(v.trim().to_owned()),
                Some(("version", v)) => version = Some(v.trim().to_owned()),
                _ => {}
            }
        }
        Some(Self {
            repo: repo?,
            version: version?,
        })
    }

    fn render(&self) -> String {
        format!("repo={}\nversion={}\n", self.repo, self.version)
    }
}

/// The set `current` points at, and what it says about itself.
pub fn installed(root: &Path) -> Option<Source> {
    let text = std::fs::read_to_string(root.join("current").join(SOURCE_FILE)).ok()?;
    Source::parse(&text)
}

/// Every `.onnx` in the installed set — the fallback download list.
///
/// **Second choice.** [`set_files`] asks the revision what it contains, which is the only list
/// that can grow; this one can only ever re-fetch what the board already has, so a revision that
/// added a tenth policy would install nine and the tag would have been for nothing. It is here
/// for a revision tagged before the manifest existed, and goes when every tagged set carries one
/// — the same rule, and the same wording, as `seed-policies.sh`'s `FALLBACK_FILES`.
fn installed_files(root: &Path) -> Vec<String> {
    let Ok(entries) = std::fs::read_dir(root.join("current")) else {
        return Vec::new();
    };
    let mut names: Vec<String> = entries
        .filter_map(|e| e.ok())
        .map(|e| e.file_name().to_string_lossy().into_owned())
        .filter(|n| n.ends_with(".onnx"))
        .collect();
    names.sort();
    names
}

/// A tag's version, as a list of numbers, or `None` when it is not a version at all.
///
/// `v3` is `[3]`, `v1.2.0` is `[1, 2, 0]`, `nightly` is nothing. Numbers rather than a string
/// compare, because `v10` has to sort above `v9` and lexically it does not.
fn version_of(tag: &str) -> Option<Vec<u64>> {
    let parts: Vec<u64> = tag
        .trim_start_matches(['v', 'V'])
        .split(['.', '-', '_'])
        .map(|part| part.parse().ok())
        .collect::<Option<Vec<u64>>>()?;
    (!parts.is_empty()).then_some(parts)
}

/// Tags in a Hub repo, newest first.
///
/// **The Hub returns refs in no useful order and carries no dates on them.** Our own set comes
/// back as `v3, v1, v2`, so neither the list nor its reverse says which is newest — and an
/// earlier version of this took the reverse and confidently reported v2 as newer than v3.
///
/// Ordering is therefore by version: the numbers in the tag, compared as numbers. A tag that is
/// not a version keeps its place at the end and never counts as newest, so
/// `robotctl policy update` cannot land on somebody's `experimental` because it sorted oddly —
/// naming it explicitly still works. That is a narrower claim than an ordering over arbitrary
/// names, which is the guess worth not making.
async fn tags(client: &reqwest::Client, repo: &str) -> Result<Vec<String>, Error> {
    let url = format!("https://huggingface.co/api/models/{repo}/refs");
    let bytes = http::get_bytes(client, &url, None).await?;
    let refs: serde_json::Value = serde_json::from_slice(&bytes)
        .map_err(|e| Error::Network(format!("parsing refs for {repo}: {e}")))?;
    let mut names: Vec<String> = refs
        .get("tags")
        .and_then(|t| t.as_array())
        .map(|tags| {
            tags.iter()
                .filter_map(|t| t.get("name")?.as_str().map(str::to_owned))
                .collect()
        })
        .unwrap_or_default();
    // Versions first and highest first; everything else after, in the order the Hub gave it.
    names.sort_by(|a, b| match (version_of(a), version_of(b)) {
        (Some(a), Some(b)) => b.cmp(&a),
        (Some(_), None) => std::cmp::Ordering::Less,
        (None, Some(_)) => std::cmp::Ordering::Greater,
        (None, None) => std::cmp::Ordering::Equal,
    });
    Ok(names)
}

/// What is installed against what the repo offers.
pub async fn check(root: &Path) -> crate::proto::PolicyCheckResult {
    check_or(root, None).await
}

/// [`check`], and for a set that is not installed, what `fallback` offers.
///
/// A detector other than the duck's is never seeded, so "nothing installed" is its state until
/// `updaterd`'s first refresh reaches the Hub — and the useful answer then is what the Hub has: `repo` set and
/// `installed` absent. Without a fallback (the policies), nothing installed stays an empty answer.
pub async fn check_or(root: &Path, fallback: Option<&str>) -> crate::proto::PolicyCheckResult {
    // Nothing installed is not a network problem, and saying so through `unreachable` reported a
    // healthy Hub as unreachable on a board whose only fault was having no set yet. An empty
    // `repo` says it on its own, unambiguously — there is no other way to get one.
    let source = installed(root);
    let repo = match (&source, fallback) {
        (Some(source), _) => source.repo.clone(),
        (None, Some(fallback)) => fallback.to_owned(),
        (None, None) => return crate::proto::PolicyCheckResult::default(),
    };

    let mut result = crate::proto::PolicyCheckResult {
        repo: Some(repo.clone()),
        installed: source.map(|s| s.version),
        ..Default::default()
    };

    let client = match http::client() {
        Ok(client) => client,
        Err(e) => {
            result.unreachable = Some(e.to_string());
            return result;
        }
    };
    match tags(&client, &repo).await {
        // An unreachable Hub is a fact about the network, not a failure of the question. The
        // robot is walking either way, and a caller shown "could not reach the Hub" beside what
        // is installed knows more than one shown an error.
        Err(e) => result.unreachable = Some(e.to_string()),
        Ok(versions) => {
            result.available = versions.iter().find(|t| version_of(t).is_some()).cloned();
            result.versions = versions;
        }
    }
    result
}

/// What a revision says it contains, and the manifest bytes to install beside it.
///
/// Empty when the revision has no `manifest.json`, or one nothing can be read out of — which is
/// a fact about an older tag rather than a failure, so the caller falls back rather than
/// refusing. The bytes are returned verbatim rather than re-serialised: `robotd` reads fields
/// this crate has no type for, and a round trip through the subset understood here would drop
/// them.
async fn set_files(
    client: &reqwest::Client,
    repo: &str,
    version: &str,
) -> (Vec<String>, Option<Vec<u8>>) {
    let url = format!("https://huggingface.co/{repo}/resolve/{version}/{MANIFEST_FILE}");
    let Ok(bytes) = http::get_bytes(client, &url, None).await else {
        return (Vec::new(), None);
    };
    let files = files_in_manifest(&bytes);
    match files.is_empty() {
        true => (files, None),
        false => (files, Some(bytes)),
    }
}

/// The `file` of every policy a manifest lists, and nothing that is not a plain file name.
///
/// The manifest is somebody else's document — the repo is configurable, and a community set is
/// anyone's — so a `file` naming `../../etc/anything` would otherwise choose the directory it
/// lands in. `seed-policies.sh` applies the same rule to the same field.
fn files_in_manifest(bytes: &[u8]) -> Vec<String> {
    let Ok(manifest) = serde_json::from_slice::<serde_json::Value>(bytes) else {
        return Vec::new();
    };
    manifest
        .get("policies")
        .and_then(|p| p.as_array())
        .map(|policies| {
            policies
                .iter()
                .filter_map(|p| p.get("file")?.as_str())
                .filter(|file| !file.contains(['/', '\\']) && !file.starts_with('.'))
                .map(str::to_owned)
                .collect()
        })
        .unwrap_or_default()
}

/// Where an install of a set has got to, for whoever is waiting on it.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum SetProgress {
    /// `bytes` of file `index` (from 0) of `of` have arrived; `total` when the server said.
    Downloading {
        file: String,
        index: usize,
        of: usize,
        bytes: u64,
        total: Option<u64>,
    },
    /// The files are in place and `unit` is being restarted onto them.
    Restarting { unit: &'static str },
}

impl SetProgress {
    /// The whole install as 0–100: files count equally, since the sizes of the ones not started
    /// are not known. `None` once the downloads are over.
    pub fn percent(&self) -> Option<u8> {
        match self {
            Self::Downloading {
                index,
                of,
                bytes,
                total,
                ..
            } => {
                let within = match total {
                    Some(total) if *total > 0 => (*bytes as f64 / *total as f64).min(1.0),
                    _ => 0.0,
                };
                Some((((*index as f64 + within) / (*of).max(1) as f64) * 100.0) as u8)
            }
            Self::Restarting { .. } => None,
        }
    }

    /// One phrase for a person: which file, how far.
    pub fn describe(&self) -> String {
        const MB: f64 = 1024.0 * 1024.0;
        match self {
            Self::Downloading {
                file,
                index,
                of,
                bytes,
                total,
            } => match total {
                Some(total) => format!(
                    "downloading {file} ({} of {of}), {:.1} of {:.1} MB",
                    index + 1,
                    *bytes as f64 / MB,
                    *total as f64 / MB
                ),
                None => format!(
                    "downloading {file} ({} of {of}), {:.1} MB so far",
                    index + 1,
                    *bytes as f64 / MB
                ),
            },
            Self::Restarting { unit } => format!("restarting {unit}"),
        }
    }
}

/// Where [`install_set`] reports to. Unbounded and never awaited: nobody watching is not a
/// reason for a download to wait.
pub type SetProgressSink = tokio::sync::mpsc::UnboundedSender<SetProgress>;

/// Download one revision of the official policy set into `root`, and point `current` at it.
pub async fn install(root: &Path, version: Option<&str>) -> Result<Installed, Error> {
    install_set(root, version, Contents::Manifest, None).await
}

/// Which repo [`install_set`] installs from, and whether that moves the set off the repo it was
/// installed from.
///
/// The installed set's own `.source`, so a board pointed at a fork stays on it; the table's repo
/// for a set never installed, or for one installed from a repo the table's model left.
fn source_for(live: Option<&Source>, contents: Contents<'_>) -> Result<(Source, bool), Error> {
    match (live, contents) {
        (
            Some(live),
            Contents::Fixed {
                repo, superseded, ..
            },
        ) if superseded.contains(&live.repo.as_str()) => Ok((
            Source {
                repo: repo.to_owned(),
                version: String::new(),
            },
            true,
        )),
        (Some(live), _) => Ok((live.clone(), false)),
        // Nothing here yet: a detector fetched for the first time, from the table's repo.
        (None, Contents::Fixed { repo, .. }) => Ok((
            Source {
                repo: repo.to_owned(),
                version: String::new(),
            },
            false,
        )),
        (None, Contents::Manifest) => Err(Error::Network(
            "no policy set is installed, so there is no repo to install from".into(),
        )),
    }
}

/// Download one revision of a repo into `root`, and point `current` at it.
///
/// Nothing partial goes live: the files land in a staging directory and the symlink moves only
/// once every one of them has arrived. Same rule the seeder follows, and for the same reason —
/// a half-written set is one a restarting `robotd` (or `mediad`) could read.
pub async fn install_set(
    root: &Path,
    version: Option<&str>,
    contents: Contents<'_>,
    watcher: Option<&SetProgressSink>,
) -> Result<Installed, Error> {
    let live = installed(root);
    let (source, moving) = source_for(live.as_ref(), contents)?;
    let client = http::client()?;

    let version = match version {
        Some(version) => version.to_owned(),
        // The newest *version*, not merely the first tag: a repo whose tags are all names rather
        // than versions has no newest, and picking one would be a coin toss with a robot's gait
        // riding on it.
        None => tags(&client, &source.repo)
            .await?
            .into_iter()
            .find(|tag| version_of(tag).is_some())
            .ok_or_else(|| {
                Error::Network(format!(
                    "{} has no version tags — name a revision to install",
                    source.repo
                ))
            })?,
    };

    let first = live.is_none();
    // A set moving to another repo is replaced even at the same tag: `v1` there is not `v1` here.
    let previous = live
        .map(|live| live.version)
        .filter(|v| moving || *v != version);
    if !first && previous.is_none() {
        return Ok(Installed {
            version,
            previous: None,
            first,
        });
    }

    let (files, manifest) = match contents {
        Contents::Manifest => {
            let (files, manifest) = set_files(&client, &source.repo, &version).await;
            match files.is_empty() {
                false => (files, manifest),
                true => (installed_files(root), None),
            }
        }
        Contents::Fixed { files, .. } => (files.to_vec(), None),
    };
    if files.is_empty() {
        return Err(Error::Network(format!(
            "{}@{version} lists no policies, and the installed set has no .onnx files to \
             replace — there is nothing to fetch",
            source.repo
        )));
    }

    let staging = root.join("releases").join(".staging-install");
    let _ = std::fs::remove_dir_all(&staging);
    std::fs::create_dir_all(&staging).map_err(|e| Error::Io {
        path: staging.clone(),
        source: e,
    })?;

    // `download_to`, not `get_bytes`. The latter is for manifests and API replies and enforces a
    // one-megabyte ceiling with the message "implausibly large for metadata" — which a policy is
    // not, and which today's are only just under. A retrain that produced a slightly larger
    // network would have failed to install with a sentence about metadata.
    //
    // **Every file is said twice in the journal, when it starts and when it is whole.** A set is
    // megabytes over a robot's wifi; a download that logged nothing until it finished was
    // indistinguishable, from the journal, from one that never would.
    for (index, name) in files.iter().enumerate() {
        let url = format!(
            "https://huggingface.co/{}/resolve/{version}/{name}",
            source.repo
        );
        tracing::info!(repo = %source.repo, %version, file = %name, "set: downloading");
        let started = std::time::Instant::now();
        // Per file, so each forwarder ends with its file's download.
        let (progress, mut chunks) = tokio::sync::mpsc::unbounded_channel::<(u64, Option<u64>)>();
        let forward = {
            let watcher = watcher.cloned();
            let (file, of) = (name.clone(), files.len());
            tokio::spawn(async move {
                while let Some((bytes, total)) = chunks.recv().await {
                    if let Some(watcher) = &watcher {
                        let _ = watcher.send(SetProgress::Downloading {
                            file: file.clone(),
                            index,
                            of,
                            bytes,
                            total,
                        });
                    }
                }
            })
        };
        let downloaded = http::download_to(&client, &url, &staging.join(name), None, &progress)
            .await
            .inspect_err(|error| {
                tracing::warn!(repo = %source.repo, %version, file = %name, %error, "set: download failed");
                // Half a set is worse than none: leaving it would make the next attempt look
                // like a resume of something that was never coherent.
                let _ = std::fs::remove_dir_all(&staging);
            });
        drop(progress);
        let _ = forward.await;
        let bytes = downloaded?;
        tracing::info!(
            file = %name,
            bytes,
            seconds = format!("{:.1}", started.elapsed().as_secs_f64()),
            "set: downloaded"
        );
    }

    // **The manifest is installed with the set, not just read to build the list.** `robotd`
    // reads `<current>/manifest.json` to know which policies are skills and how each one is
    // tuned; a set installed without it falls back to the three names this build was compiled
    // with. So an update that fetched only the `.onnx` files would quietly undo every skill the
    // set declares — the exact coupling the manifest exists to remove, reintroduced by the
    // command whose whole job is moving between revisions.
    if let Some(manifest) = &manifest {
        std::fs::write(staging.join(MANIFEST_FILE), manifest).map_err(|e| Error::Io {
            path: staging.join(MANIFEST_FILE),
            source: e,
        })?;
    }

    let recorded = Source {
        repo: source.repo.clone(),
        version: version.clone(),
    };
    std::fs::write(staging.join(SOURCE_FILE), recorded.render()).map_err(|e| Error::Io {
        path: staging.join(SOURCE_FILE),
        source: e,
    })?;

    let name = format!("{SET_PREFIX}{version}");
    let dest = root.join("releases").join(&name);
    let _ = std::fs::remove_dir_all(&dest);
    std::fs::rename(&staging, &dest).map_err(|e| Error::Io {
        path: dest.clone(),
        source: e,
    })?;

    swap_current(root, &name)?;
    prune(root, &name, previous.as_deref());
    Ok(Installed {
        version,
        previous,
        first,
    })
}

/// Drop older sets, keeping the live one and the one it replaced.
///
/// Every install is a new directory of about seven megabytes, in a place nothing else tidies, so
/// somebody moving back and forth between revisions would fill an eMMC. The previous one is kept
/// deliberately: **rollback does not run hooks** (`Engine::post_swap` is on the apply path only),
/// so reverting the daemon does not revert its policies, and pointing `current` back at the kept
/// set is the recovery when a policy is what went wrong.
///
/// Best effort. A set that cannot be removed is disk space, not a failed install, and undoing a
/// good install over it would be the wrong trade.
fn prune(root: &Path, keep: &str, previous: Option<&str>) {
    let previous = previous.map(|v| format!("{SET_PREFIX}{v}"));
    let Ok(entries) = std::fs::read_dir(root.join("releases")) else {
        return;
    };
    for entry in entries.flatten() {
        let name = entry.file_name().to_string_lossy().into_owned();
        // `seed-` only. Anything else under here belongs to whatever installed it, which is the
        // rule the seeder opens with and this must not be the exception to.
        if !name.starts_with(SET_PREFIX) || name == keep || Some(&name) == previous.as_ref() {
            continue;
        }
        if let Err(e) = std::fs::remove_dir_all(entry.path()) {
            tracing::warn!(set = %name, error = %e, "could not remove an old policy set");
        }
    }
}

/// Point `current` at `releases/<name>`, atomically.
///
/// Relative to the link's own directory, like the seeder writes it and like the updater's own
/// `current` — an absolute target resolves against the wrong place the moment the root moves.
fn swap_current(root: &Path, name: &str) -> Result<(), Error> {
    let staged = root.join("current.new");
    let _ = std::fs::remove_file(&staged);
    let target: PathBuf = ["releases", name].iter().collect();
    std::os::unix::fs::symlink(&target, &staged).map_err(|e| Error::Io {
        path: staged.clone(),
        source: e,
    })?;
    std::fs::rename(&staged, root.join("current")).map_err(|e| Error::Io {
        path: root.join("current"),
        source: e,
    })
}

/// Whether a detector set may be moved to its repo's newest version with nobody asking.
///
/// What `updaterd` decides at every start (`Engine::refresh_detectors`): detectors follow their
/// Hub repo, so a retrain reaches every robot at its next update or boot without anybody running
/// `robotctl detector update`. **Only a set that is ours moves**: nothing installed yet, or
/// `current` pointing at a `releases/seed-*` set whose `.source` names the table's repo. A board
/// pointed at a fork, or at a model somebody loaded by hand outside `releases/`, is theirs, and
/// a refresh that replaced it would undo their choice on every boot.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Refresh {
    /// Install the newest version (which may be what is installed already — `install_set`
    /// answers that without downloading anything).
    Follow,
    /// Leave it, for the reason given.
    Leave(&'static str),
}

///
/// `on_demand` is the row's (`robotd_params::DetectorKind::on_demand`): such a detector is not
/// fetched for the first time here, only kept current once somebody has installed it.
/// `superseded` is the row's too: a set from one of those repos is ours, and follows.
pub fn refresh_of(root: &Path, repo: &str, superseded: &[&str], on_demand: bool) -> Refresh {
    let link = match std::fs::read_link(root.join("current")) {
        Ok(link) => link,
        // No `current` at all is a detector never installed: the ordinary state of every one but
        // the duck's before this existed.
        Err(e) if e.kind() == std::io::ErrorKind::NotFound && !root.join("current").exists() => {
            return match on_demand {
                true => Refresh::Leave("not installed, and fetched only when asked for"),
                false => Refresh::Follow,
            };
        }
        Err(_) => return Refresh::Leave("current is not a symlink"),
    };
    let ours = link
        .strip_prefix("releases")
        .ok()
        .and_then(|rest| rest.to_str())
        .is_some_and(|name| name.starts_with(SET_PREFIX) && !name.contains('/'));
    if !ours {
        return Refresh::Leave("current points outside releases/seed-*");
    }
    match installed(root) {
        Some(source) if source.repo == repo || superseded.contains(&source.repo.as_str()) => {
            Refresh::Follow
        }
        Some(_) => Refresh::Leave("installed from another repo"),
        None => Refresh::Leave("the installed set does not say where it came from"),
    }
}

#[cfg(test)]
#[allow(clippy::items_after_test_module)]
mod tests {
    use super::*;

    fn detector_root(link: Option<&str>, source: Option<&str>) -> tempfile::TempDir {
        let dir = tempfile::tempdir().unwrap();
        if let Some(link) = link {
            let set = dir.path().join(link);
            std::fs::create_dir_all(&set).unwrap();
            if let Some(source) = source {
                std::fs::write(set.join(SOURCE_FILE), source).unwrap();
            }
            std::os::unix::fs::symlink(link, dir.path().join("current")).unwrap();
        }
        dir
    }

    /// Detectors follow their repo: nothing installed, or a seeded set from the table's repo,
    /// moves; a fork, a hand-loaded model or a set that will not say where it came from does not.
    #[test]
    fn only_a_detector_set_that_is_ours_follows_the_hub() {
        let repo = "pollen-robotics/microduck-duck-detector";
        let ours = format!("repo={repo}\nversion=duck-v1\n");
        let fork = "repo=someone/their-ducks\nversion=v9\n";

        assert_eq!(
            refresh_of(detector_root(None, None).path(), repo, &[], false),
            Refresh::Follow
        );
        assert_eq!(
            refresh_of(
                detector_root(Some("releases/seed-duck-v1"), Some(&ours)).path(),
                repo,
                &[],
                false
            ),
            Refresh::Follow
        );
        // An on-demand detector is not fetched unasked, and follows its repo once installed.
        assert!(matches!(
            refresh_of(detector_root(None, None).path(), repo, &[], true),
            Refresh::Leave(_)
        ));
        assert_eq!(
            refresh_of(
                detector_root(Some("releases/seed-duck-v1"), Some(&ours)).path(),
                repo,
                &[],
                true
            ),
            Refresh::Follow
        );
        assert!(matches!(
            refresh_of(
                detector_root(Some("releases/seed-v9"), Some(fork)).path(),
                repo,
                &[],
                false
            ),
            Refresh::Leave(_)
        ));
        assert!(matches!(
            refresh_of(
                detector_root(Some("releases/seed-v1"), None).path(),
                repo,
                &[],
                false
            ),
            Refresh::Leave(_)
        ));
        assert!(matches!(
            refresh_of(
                detector_root(Some("mine"), Some(&ours)).path(),
                repo,
                &[],
                false
            ),
            Refresh::Leave(_)
        ));
    }

    /// **A detector whose model moved to another repo moves with it.** A set installed from a
    /// repo the row names as replaced is ours: the refresh follows it, from the row's repo, and
    /// replaces it even at the same tag — the `v1` of the old repo is not the new one's.
    /// Anything else installed keeps its own repo.
    #[test]
    fn a_set_from_a_replaced_repo_moves_to_the_tables() {
        let repo = "pollen-robotics/microduck-object-detector";
        let old = "apirrone/microduck-object-detector";
        let from_old = format!("repo={old}\nversion=v1\n");
        let root = detector_root(Some("releases/seed-v1"), Some(&from_old));
        assert!(matches!(
            refresh_of(root.path(), repo, &[], false),
            Refresh::Leave(_)
        ));
        assert_eq!(
            refresh_of(root.path(), repo, &[old], false),
            Refresh::Follow
        );

        let files = ["object_detect.rknn".to_owned()];
        let fixed = Contents::Fixed {
            files: &files,
            repo,
            superseded: &[old],
        };
        let live = installed(root.path()).unwrap();
        let (source, moving) = source_for(Some(&live), fixed).unwrap();
        assert_eq!((source.repo.as_str(), moving), (repo, true));

        let fork = Source {
            repo: "someone/their-objects".into(),
            version: "v9".into(),
        };
        let (source, moving) = source_for(Some(&fork), fixed).unwrap();
        assert_eq!(source, fork);
        assert!(!moving);

        let (source, moving) = source_for(None, fixed).unwrap();
        assert_eq!((source.repo.as_str(), moving), (repo, false));
        assert!(source_for(None, Contents::Manifest).is_err());
    }

    /// A stand-in for the Hub's two answers [`follow`] needs: a branch's commit, and a file at a
    /// commit. `files` is `(commit, file) -> bytes`; every request is counted.
    struct StandInHub {
        commit: std::sync::Mutex<String>,
        files: std::sync::Mutex<std::collections::HashMap<(String, String), Vec<u8>>>,
        requests: std::sync::atomic::AtomicUsize,
    }

    async fn stand_in_hub(hub: std::sync::Arc<StandInHub>) -> String {
        use axum::response::IntoResponse;
        let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        let port = listener.local_addr().unwrap().port();
        let app = axum::Router::new().fallback(move |uri: axum::http::Uri| {
            let hub = hub.clone();
            async move {
                hub.requests
                    .fetch_add(1, std::sync::atomic::Ordering::SeqCst);
                let path = uri.path().trim_start_matches('/').to_owned();
                if path.starts_with("api/models/") && path.ends_with("/revision/main") {
                    let sha = hub.commit.lock().unwrap().clone();
                    return serde_json::json!({ "sha": sha })
                        .to_string()
                        .into_response();
                }
                // <org>/<name>/resolve/<commit>/<file>
                let parts: Vec<&str> = path.split('/').collect();
                if let [_, _, "resolve", commit, file] = parts.as_slice() {
                    let key = (commit.to_string(), file.to_string());
                    if let Some(bytes) = hub.files.lock().unwrap().get(&key) {
                        return bytes.clone().into_response();
                    }
                }
                axum::http::StatusCode::NOT_FOUND.into_response()
            }
        });
        tokio::spawn(async move { axum::serve(listener, app).await.unwrap() });
        format!("http://127.0.0.1:{port}")
    }

    /// **A followed model is downloaded once, kept quiet while its repo does not move, and
    /// replaced whole when it does.** The first follow installs every file and the manifest; the
    /// next costs one request and writes nothing; a push moves both files together; a commit
    /// that is missing a file changes nothing on disk and leaves no staging behind.
    #[tokio::test]
    async fn a_followed_model_moves_with_its_repo_and_only_then() {
        let hub = std::sync::Arc::new(StandInHub {
            commit: std::sync::Mutex::new("c1".into()),
            files: Default::default(),
            requests: Default::default(),
        });
        let put = |commit: &str, file: &str, body: &str| {
            hub.files
                .lock()
                .unwrap()
                .insert((commit.into(), file.into()), body.as_bytes().to_vec());
        };
        put("c1", "footsteps.onnx", "policy-1");
        put("c1", "footstepnet.onnx", "planner-1");
        put("c1", "manifest.json", "{\"duration_s\": 3}");
        let base = stand_in_hub(hub.clone()).await;
        let library = tempfile::tempdir().unwrap();
        let files = ["footsteps.onnx", "footstepnet.onnx"];
        let dir = library.path().join("org/steps/main");
        let read = |file: &str| std::fs::read_to_string(dir.join(file)).unwrap();
        let requests = || hub.requests.load(std::sync::atomic::Ordering::SeqCst);

        let first = follow_at(
            &base,
            library.path(),
            "org/steps",
            &files,
            Expectations::here(None),
        )
        .await
        .unwrap();
        assert!(first.first && first.changed(), "{first:?}");
        assert_eq!(first.commit, "c1");
        assert_eq!(
            (read("footsteps.onnx"), read("footstepnet.onnx")),
            ("policy-1".into(), "planner-1".into())
        );
        assert_eq!(read("manifest.json"), "{\"duration_s\": 3}");
        assert_eq!(recorded_commit(&dir).as_deref(), Some("c1"));

        let before = requests();
        let again = follow_at(
            &base,
            library.path(),
            "org/steps",
            &files,
            Expectations::here(None),
        )
        .await
        .unwrap();
        assert!(!again.changed(), "{again:?}");
        assert_eq!(requests() - before, 1, "nothing changed: one request");

        put("c2", "footsteps.onnx", "policy-2");
        put("c2", "footstepnet.onnx", "planner-2");
        *hub.commit.lock().unwrap() = "c2".into();
        let moved = follow_at(
            &base,
            library.path(),
            "org/steps",
            &files,
            Expectations::here(None),
        )
        .await
        .unwrap();
        assert_eq!(moved.previous.as_deref(), Some("c1"));
        assert!(!moved.first);
        assert_eq!(
            (read("footsteps.onnx"), read("footstepnet.onnx")),
            ("policy-2".into(), "planner-2".into())
        );
        // A commit without a manifest leaves the last one: absence is not a statement.
        assert_eq!(read("manifest.json"), "{\"duration_s\": 3}");

        put("c3", "footsteps.onnx", "policy-3");
        *hub.commit.lock().unwrap() = "c3".into();
        assert!(
            follow_at(
                &base,
                library.path(),
                "org/steps",
                &files,
                Expectations::here(None)
            )
            .await
            .is_err()
        );
        assert_eq!(
            (read("footsteps.onnx"), read("footstepnet.onnx")),
            ("policy-2".into(), "planner-2".into()),
            "half a commit never goes live"
        );
        assert_eq!(recorded_commit(&dir).as_deref(), Some("c2"));
        assert!(!library.path().join("org/steps/.staging-main").exists());

        // A file removed by hand is fetched again even though the commit has not moved.
        put("c3", "footstepnet.onnx", "planner-3");
        follow_at(
            &base,
            library.path(),
            "org/steps",
            &files,
            Expectations::here(None),
        )
        .await
        .unwrap();
        std::fs::remove_file(dir.join("footstepnet.onnx")).unwrap();
        let repaired = follow_at(
            &base,
            library.path(),
            "org/steps",
            &files,
            Expectations::here(None),
        )
        .await
        .unwrap();
        assert!(repaired.changed());
        assert_eq!(read("footstepnet.onnx"), "planner-3");

        // A commit that says it is for another robot is not installed.
        put("c4", "footsteps.onnx", "policy-4");
        put("c4", "footstepnet.onnx", "planner-4");
        put("c4", "manifest.json", "{\"obs_len\": 7, \"action_len\": 3}");
        *hub.commit.lock().unwrap() = "c4".into();
        let refused = follow_at(
            &base,
            library.path(),
            "org/steps",
            &files,
            Expectations::here(None),
        )
        .await
        .unwrap_err()
        .to_string();
        assert!(refused.contains("will not run on this robot"), "{refused}");
        assert_eq!(read("footsteps.onnx"), "policy-3");
        assert_eq!(recorded_commit(&dir).as_deref(), Some("c3"));
    }

    /// A model's old copy goes once the new one is whole and `robotd` says it is not running it
    /// — never on a robot that did not answer.
    #[test]
    fn a_replaced_copy_goes_only_when_nothing_runs_it() {
        const MODEL: robotd_params::FollowedModel = robotd_params::FollowedModel {
            name: "grasp",
            repo: "org/grasp",
            files: &["policy.onnx"],
            superseded: &["someone/grasp"],
        };
        let library = tempfile::tempdir().unwrap();
        let old = library.path().join("someone/grasp/main");
        std::fs::create_dir_all(&old).unwrap();
        std::fs::write(old.join("policy.onnx"), b"old").unwrap();
        let old_file = old.join("policy.onnx").display().to_string();

        // The replacement is not there yet.
        assert!(remove_superseded(library.path(), &MODEL, Some(&[])).is_empty());
        let new = library.path().join("org/grasp/main");
        std::fs::create_dir_all(&new).unwrap();
        std::fs::write(new.join("policy.onnx"), b"new").unwrap();

        assert!(remove_superseded(library.path(), &MODEL, None).is_empty());
        assert!(remove_superseded(library.path(), &MODEL, Some(&[old_file])).is_empty());
        assert!(old.exists());
        assert_eq!(
            remove_superseded(library.path(), &MODEL, Some(&[])),
            [library.path().join("someone/grasp")]
        );
        assert!(!old.exists());
        assert!(new.join("policy.onnx").exists());
    }

    /// The percentage `robotctl` prints runs once from 0 to 100 over the whole set, not once per
    /// file, and what `BUSY` says names the file.
    #[test]
    fn set_progress_is_one_run_over_the_whole_set() {
        let at = |index, bytes| SetProgress::Downloading {
            file: "object_detect.onnx".into(),
            index,
            of: 2,
            bytes,
            total: Some(10 * 1024 * 1024),
        };
        assert_eq!(at(0, 0).percent(), Some(0));
        assert_eq!(at(0, 5 * 1024 * 1024).percent(), Some(25));
        assert_eq!(at(1, 0).percent(), Some(50));
        assert_eq!(at(1, 10 * 1024 * 1024).percent(), Some(100));
        assert_eq!(
            at(1, 5 * 1024 * 1024).describe(),
            "downloading object_detect.onnx (2 of 2), 5.0 of 10.0 MB"
        );
        let restarting = SetProgress::Restarting {
            unit: "mediad.service",
        };
        assert_eq!(restarting.percent(), None);
        assert_eq!(restarting.describe(), "restarting mediad.service");
    }

    #[test]
    fn a_source_record_round_trips() {
        let source = Source {
            repo: "pollen-robotics/microduck-policies".into(),
            version: "v1".into(),
        };
        assert_eq!(Source::parse(&source.render()), Some(source));
    }

    /// The seeder writes a `fetched=` line this does not care about, and a later tool may write
    /// more. An older daemon must still be able to read where a set came from — the alternative
    /// is a robot that cannot answer "what am I running" because something added a field.
    #[test]
    fn unknown_keys_in_a_source_record_are_ignored() {
        let text = "repo=org/set\nversion=v3\nfetched=2026-08-31T00:00:00Z\nfuture=whatever\n";
        assert_eq!(
            Source::parse(text),
            Some(Source {
                repo: "org/set".into(),
                version: "v3".into()
            })
        );
    }

    /// A record missing either half is not a record. Guessing a repo would send `check` to ask
    /// the wrong one, and guessing a version would report an upgrade that is really a sidegrade.
    #[test]
    fn an_incomplete_source_record_is_no_record() {
        assert_eq!(Source::parse("repo=org/set\n"), None);
        assert_eq!(Source::parse("version=v1\n"), None);
        assert_eq!(Source::parse(""), None);
    }

    /// `current` is a relative symlink beside `releases/`, so a root that moves — a test
    /// directory, a board with a different layout — keeps working.
    #[test]
    fn current_is_swapped_to_a_relative_target() {
        let tmp = tempfile::tempdir().unwrap();
        let root = tmp.path();
        std::fs::create_dir_all(root.join("releases/seed-v2")).unwrap();
        std::fs::write(root.join("releases/seed-v2/alpha_walking.onnx"), "w").unwrap();

        swap_current(root, "seed-v2").unwrap();
        assert_eq!(
            std::fs::read_link(root.join("current")).unwrap(),
            Path::new("releases/seed-v2")
        );
        assert!(root.join("current/alpha_walking.onnx").exists());
    }

    /// Swapping over an existing link replaces it rather than landing inside what it points at,
    /// which is the mistake a plain `mv` onto a symlink-to-directory makes.
    #[test]
    fn swapping_replaces_an_existing_link() {
        let tmp = tempfile::tempdir().unwrap();
        let root = tmp.path();
        for name in ["seed-v1", "seed-v2"] {
            std::fs::create_dir_all(root.join("releases").join(name)).unwrap();
        }
        swap_current(root, "seed-v1").unwrap();
        swap_current(root, "seed-v2").unwrap();

        assert_eq!(
            std::fs::read_link(root.join("current")).unwrap(),
            Path::new("releases/seed-v2")
        );
        assert!(!root.join("releases/seed-v1/releases").exists());
    }

    /// **The download list comes from the revision being installed**, which is the only list
    /// that can contain a policy the board has never seen. Taking it from the installed set
    /// instead would make a tenth policy unreachable by `policy update` — installable only by a
    /// daemon release, which is what the whole channel exists to stop.
    #[test]
    fn the_download_list_is_what_the_revision_says_it_has() {
        let manifest = serde_json::json!({
            "schema_version": 1,
            "policies": [
                { "file": "alpha_walking.onnx", "kind": "perpetual" },
                { "file": "polite_bow.onnx", "kind": "episodic", "duration_s": 1.0 },
            ]
        });
        assert_eq!(
            files_in_manifest(&serde_json::to_vec(&manifest).unwrap()),
            vec![
                "alpha_walking.onnx".to_string(),
                "polite_bow.onnx".to_string()
            ]
        );
    }

    /// The manifest is somebody else's document and its `file` is pasted into a path. A name
    /// that climbs out of the staging directory is dropped rather than fetched.
    #[test]
    fn a_manifest_file_name_cannot_leave_the_staging_directory() {
        let manifest = serde_json::json!({
            "policies": [
                { "file": "../../etc/systemd/system/robotd.service" },
                { "file": "sub/dir/policy.onnx" },
                { "file": ".source" },
                { "file": "good.onnx" },
            ]
        });
        assert_eq!(
            files_in_manifest(&serde_json::to_vec(&manifest).unwrap()),
            vec!["good.onnx".to_string()]
        );
    }

    /// A revision tagged before the manifest existed says nothing, which is a fact about the tag
    /// rather than a failure — `install` falls back to what the board holds.
    #[test]
    fn a_revision_without_a_manifest_says_nothing() {
        assert!(files_in_manifest(b"not json at all").is_empty());
        assert!(files_in_manifest(b"{}").is_empty());
        assert!(files_in_manifest(br#"{"policies": []}"#).is_empty());
    }

    /// The fallback list is what is on the board, so a revision with no manifest still replaces
    /// a set file for file. The `.source` record is not one of them.
    #[test]
    fn the_fetch_list_is_what_the_installed_set_holds() {
        let tmp = tempfile::tempdir().unwrap();
        let root = tmp.path();
        std::fs::create_dir_all(root.join("releases/seed-v1")).unwrap();
        for name in ["alpha_walking.onnx", "roulade.onnx"] {
            std::fs::write(root.join("releases/seed-v1").join(name), "x").unwrap();
        }
        std::fs::write(
            root.join("releases/seed-v1/.source"),
            "repo=o/r\nversion=v1\n",
        )
        .unwrap();
        swap_current(root, "seed-v1").unwrap();

        assert_eq!(
            installed_files(root),
            vec!["alpha_walking.onnx".to_string(), "roulade.onnx".to_string()],
            "the .source record is not a policy"
        );
    }

    /// Installs accumulate a directory each, so moving between revisions a few times would fill
    /// an eMMC with sets nothing else tidies.
    #[test]
    fn old_sets_are_pruned_to_the_live_one_and_its_predecessor() {
        let tmp = tempfile::tempdir().unwrap();
        let root = tmp.path();
        for name in ["seed-v1", "seed-v2", "seed-v3", "from-a-tool"] {
            std::fs::create_dir_all(root.join("releases").join(name)).unwrap();
        }

        prune(root, "seed-v3", Some("v2"));

        let mut left: Vec<String> = std::fs::read_dir(root.join("releases"))
            .unwrap()
            .filter_map(|e| e.ok())
            .map(|e| e.file_name().to_string_lossy().into_owned())
            .collect();
        left.sort();
        assert_eq!(
            left,
            vec![
                "from-a-tool".to_string(),
                "seed-v2".to_string(),
                "seed-v3".to_string()
            ],
            "the live set, the one it replaced, and anything that is not ours"
        );
    }

    /// A first install has no predecessor, and must not read that as licence to keep nothing —
    /// nor to delete a set some other tool put there.
    #[test]
    fn pruning_without_a_predecessor_keeps_what_is_not_ours() {
        let tmp = tempfile::tempdir().unwrap();
        let root = tmp.path();
        for name in ["seed-v1", "from-a-tool"] {
            std::fs::create_dir_all(root.join("releases").join(name)).unwrap();
        }

        prune(root, "seed-v1", None);

        assert!(root.join("releases/seed-v1").exists());
        assert!(root.join("releases/from-a-tool").exists());
    }

    /// A revision directory, with an mtime old enough to order it.
    fn revision(dir: &Path, name: &str, age_s: u64) -> std::path::PathBuf {
        let path = dir.join(name);
        std::fs::create_dir_all(&path).expect("mkdir");
        std::fs::write(path.join("policy.onnx"), name).expect("policy");
        let when = std::time::SystemTime::now() - std::time::Duration::from_secs(age_s);
        std::fs::File::open(&path)
            .and_then(|f| f.set_times(std::fs::FileTimes::new().set_modified(when)))
            .expect("mtime");
        path
    }

    /// **The library was the one directory here that nothing tidied.** Every `policy load
    /// <org/repo>` left ~800 KB behind for good, and `policy.fetch` is served over both radio
    /// transports — so filling a robot's eMMC took no more than a loop.
    #[test]
    fn old_revisions_of_a_repo_are_pruned_to_the_new_one_and_its_predecessor() {
        let tmp = tempfile::tempdir().unwrap();
        let repo = tmp.path().join("someone/a-gait");
        for (name, age) in [("main", 0), ("v3", 10), ("v2", 20), ("v1", 30)] {
            revision(&repo, name, age);
        }

        prune_library(&repo, "main", Some(&[]));

        let mut left: Vec<String> = std::fs::read_dir(&repo)
            .unwrap()
            .filter_map(|e| e.ok())
            .map(|e| e.file_name().to_string_lossy().into_owned())
            .collect();
        left.sort();
        assert_eq!(
            left,
            vec!["main".to_string(), "v3".to_string()],
            "the one just fetched and the one before it"
        );
    }

    /// **A revision the robot is running is kept however old it is.** Slots and skills both: a
    /// gait fetched last month and left in the walk slot is exactly what a prune must not take,
    /// and so is the bow somebody put on a button.
    #[test]
    fn a_revision_the_robot_is_using_is_never_pruned() {
        let tmp = tempfile::tempdir().unwrap();
        let repo = tmp.path().join("someone/a-gait");
        let old = revision(&repo, "v1", 300);
        for (name, age) in [("main", 0), ("v3", 10), ("v2", 20)] {
            revision(&repo, name, age);
        }

        let in_use = vec![old.join("policy.onnx").display().to_string()];
        prune_library(&repo, "main", Some(&in_use));

        assert!(old.exists(), "the gait the robot is running");
        assert!(repo.join("v3").exists(), "and the predecessor");
        assert!(!repo.join("v2").exists(), "but not the rest");
    }

    /// **A robot that did not answer prunes nothing.** Silence is not "using none of them" —
    /// it is a `robotd` that is down, which is the one state where deleting the policy it is
    /// about to come back up on would be unrecoverable.
    #[test]
    fn nothing_is_pruned_when_the_robot_did_not_say() {
        let tmp = tempfile::tempdir().unwrap();
        let repo = tmp.path().join("someone/a-gait");
        for (name, age) in [("main", 0), ("v3", 10), ("v2", 20), ("v1", 30)] {
            revision(&repo, name, age);
        }

        prune_library(&repo, "main", None);

        assert_eq!(std::fs::read_dir(&repo).unwrap().count(), 4);
    }

    fn here() -> Expectations {
        Expectations::here(Some(1))
    }

    fn manifest(json: serde_json::Value) -> PolicyManifest {
        serde_json::from_value(json).expect("a manifest")
    }

    fn files(paths: &[&str]) -> Vec<String> {
        paths.iter().map(|p| (*p).to_owned()).collect()
    }

    /// **The convention, on the repos that actually publish one.** `media/preview.mp4` is what
    /// `RemiFabre/microduck-flamingo-cycle` and most others carry, and `preview.mp4` at the root is
    /// what `Nupr-Haokun/microduck-step-up-head-brake` carries. Both have to win over anything else
    /// in the repo, which is the whole reason the order is written down rather than sorted.
    #[test]
    fn the_agreed_paths_win() {
        let listing = files(&[
            "policy.onnx",
            "manifest.json",
            "media/training.mp4",
            "media/preview.mp4",
        ]);
        assert_eq!(
            preview_in(&listing).map(String::as_str),
            Some("media/preview.mp4")
        );

        let at_root = files(&["preview.mp4", "media/other.mp4"]);
        assert_eq!(
            preview_in(&at_root).map(String::as_str),
            Some("preview.mp4")
        );
    }

    /// A repo with one clip per variant — `HannesVonEssen/microduck-stilts` carries `10cm/` and
    /// `100cm/` — has no agreed path, and the answer still has to be the same on every run. The
    /// Hub lists siblings in its own order, so "whichever came first" is not an answer.
    #[test]
    fn a_tie_is_broken_the_same_way_every_time() {
        let listing = files(&["100cm/preview.mp4", "10cm/preview.mp4"]);
        let mut reversed = listing.clone();
        reversed.reverse();
        assert_eq!(
            preview_in(&listing).map(String::as_str),
            Some("10cm/preview.mp4")
        );
        assert_eq!(preview_in(&reversed), preview_in(&listing));
    }

    /// Deeper than an agreed path but still called `preview`, which beats a video that is not.
    /// `HannesVonEssen/microduck-running` keeps both, under `legacy/` and `lineage/`.
    #[test]
    fn a_named_preview_beats_any_other_video() {
        let listing = files(&[
            "media/onnx_viewer_example.mp4",
            "lineage/iteration-11748/preview.mp4",
        ]);
        assert_eq!(
            preview_in(&listing).map(String::as_str),
            Some("lineage/iteration-11748/preview.mp4")
        );
    }

    /// A repo with a video that was never meant as a preview still shows it —
    /// `Teethyfish/microduck-collision-flamingo-ii` has only `media/onnx_viewer_example.mp4`. That
    /// is the playground's behaviour and the point is parity with it: a clip of the policy is
    /// better than no clip, and the publisher is the one who chose to ship it.
    #[test]
    fn any_video_is_better_than_none_and_a_gif_is_last() {
        let only_a_clip = files(&["policy.onnx", "media/onnx_viewer_example.mp4"]);
        assert_eq!(
            preview_in(&only_a_clip).map(String::as_str),
            Some("media/onnx_viewer_example.mp4")
        );

        let gif = files(&["policy.onnx", "media/demo.gif"]);
        assert_eq!(preview_in(&gif).map(String::as_str), Some("media/demo.gif"));

        let both = files(&["media/demo.gif", "clip.webm"]);
        assert_eq!(preview_in(&both).map(String::as_str), Some("clip.webm"));
    }

    /// Most repos on the Hub matching `microduck` are not policies at all, and the ones that are
    /// need not carry a clip. No video is `None`, not a guess at an `.onnx`.
    #[test]
    fn a_repo_with_no_video_has_no_preview() {
        assert_eq!(preview_in(&files(&["policy.onnx", "manifest.json"])), None);
        assert_eq!(preview_in(&[]), None);
    }

    /// A description is the publisher's, so it is cut to a line rather than trusted to be one.
    #[test]
    fn a_description_is_one_bounded_line() {
        assert_eq!(one_line("  Bows from a stand.  "), "Bows from a stand.");
        assert_eq!(
            one_line("Bows from a stand.\n\nThen a long note nobody asked for."),
            "Bows from a stand."
        );
        assert_eq!(one_line(""), "");

        let essay = "é".repeat(DESCRIPTION_LIMIT + 50);
        let cut = one_line(&essay);
        assert_eq!(cut.chars().count(), DESCRIPTION_LIMIT + 1, "{cut}");
        assert!(cut.ends_with('…'));
    }

    /// The file list `full=true` puts on a search hit, which is what names the video without a
    /// tree listing per repo.
    #[test]
    fn siblings_come_off_a_search_hit() {
        let hit = serde_json::json!({
            "modelId": "someone/microduck-thing",
            "siblings": [{ "rfilename": "manifest.json" }, { "rfilename": "media/preview.mp4" }]
        });
        assert_eq!(
            siblings_of(&hit),
            files(&["manifest.json", "media/preview.mp4"])
        );
        // A hit from a reply that was not asked for `full=true`, which is not a failure.
        assert!(siblings_of(&serde_json::json!({ "modelId": "a/b" })).is_empty());
    }

    /// **The real convention, taken from a policy actually published to the Hub.** These are the
    /// fields `RemiFabre/microduck-flamingo-cycle` carries, and this asserts we read the ones we
    /// act on rather than a shape we invented.
    #[test]
    fn a_real_community_manifest_parses_and_passes() {
        let m = manifest(serde_json::json!({
            "schema_version": 2, "model_api": 1, "name": "flamingo-cycle",
            "kind": "perpetual", "obs_len": 61, "action_len": 14, "action_scale": 1.0,
            "entry_pose": "standing", "duration_s": null,
            "description": "Stand on one foot, either side, on command.",
            "command": { "head": "unused (zeros)" },
            "robot": { "model": "microduck", "hw_rev": 1, "servos": "xl330" },
            "training": { "task_id": "Mjlab-FlamingoCycleHard-Flat-MicroDuck" }
        }));
        assert_eq!(m.name.as_deref(), Some("flamingo-cycle"));
        assert_eq!(m.kind.as_deref(), Some("perpetual"));
        assert_eq!(m.incompatibility(here()), None);
    }

    /// **The scoot's manifest as published**, `HannesVonEssen/microduck-backwards-scoot`: its
    /// `entry_pose` is a sentence, and it reaches the client verbatim — the client is what tells
    /// "said nothing" from "said something not understood", and asks for the word.
    #[test]
    fn entry_pose_is_passed_on_verbatim() {
        let m = manifest(serde_json::json!({
            "schema_version": 4, "model_api": 1, "kind": "perpetual",
            "obs_len": 61, "action_len": 14,
            "entry_pose": "sitting, after the official alpha_sitstand policy sits the duck down",
            "command": { "idle": [0.0, 0.0, 0.0] },
            "robot": { "model": "microduck" }
        }));
        assert_eq!(
            m.entry_pose.as_deref(),
            Some("sitting, after the official alpha_sitstand policy sits the duck down")
        );
        assert_eq!(m.incompatibility(here()), None);
    }

    /// **The unified convention, schema 2.** The official set's fields and the community's are one
    /// vocabulary now (`docs/policy-manifest.md`); a single-policy repo may carry any of them, and
    /// this reads the ones a client acts on — the encoding above all, since it is what says whether
    /// the policy can be a one-shot.
    #[test]
    fn a_schema_2_manifest_carries_the_encoding_and_chain() {
        let m = manifest(serde_json::json!({
            "schema_version": 2, "model_api": 1, "name": "ground_pick", "kind": "episodic",
            "duration_s": 2.8, "chain": false, "mode": "walk",
            "command": { "encoding": "phase", "slots": "twist.vx,twist.vy",
                         "period_s": 4.0, "end_phase": 0.7 },
            "obs_len": 61, "action_len": 14, "robot": { "model": "microduck" }
        }));
        assert_eq!(m.schema_version, Some(2));
        let command = m.command.as_ref().unwrap();
        assert_eq!(command.encoding.as_deref(), Some("phase"));
        assert_eq!(command.period_s, Some(4.0));
        assert_eq!(command.end_phase, Some(0.7));
        assert_eq!(
            m.incompatibility(here()),
            None,
            "the encoding is not a shape problem"
        );

        let roll = manifest(serde_json::json!({
            "schema_version": 2, "kind": "episodic", "duration_s": 1.0, "chain": true
        }));
        assert!(roll.chain);
        assert!(
            !PolicyManifest::default().chain,
            "absent means a single run"
        );
    }

    /// The whole point of reading the manifest: a 51-D policy is refused before 800 KB is
    /// downloaded and before the robot is asked to run it. `robotd` would refuse it at load
    /// anyway — this is the same answer, arriving where somebody can act on it.
    #[test]
    fn a_policy_the_manifest_says_is_the_wrong_shape_is_refused() {
        let m = manifest(serde_json::json!({ "obs_len": 51, "action_len": 14 }));
        let why = m.incompatibility(here()).expect("refused");
        assert!(why.contains("51") && why.contains("61 or 65"), "{why}");
        let m = manifest(serde_json::json!({ "obs_len": 61, "action_len": 16 }));
        let why = m.incompatibility(here()).expect("refused");
        assert!(why.contains("16") && why.contains("14 or 15"), "{why}");
    }

    /// **Both families pass, and only as pairs.** The mouth family's manifests (65 / 15, with a
    /// `command.mouth` line for a person) are fetched like the original's; a mix of the two —
    /// each width fine on its own — is no policy this robot runs, and is refused before the
    /// download rather than at load.
    #[test]
    fn both_families_pass_the_manifest_check_and_a_mix_does_not() {
        for (obs, actions) in [(61, 14), (65, 15)] {
            let m = manifest(serde_json::json!({
                "obs_len": obs, "action_len": actions,
                "command": { "mouth": "mouth target, rad from home" },
            }));
            assert_eq!(m.incompatibility(here()), None, "{obs} / {actions}");
        }
        for (obs, actions) in [(65, 14), (61, 15)] {
            let m = manifest(serde_json::json!({ "obs_len": obs, "action_len": actions }));
            let why = m.incompatibility(here()).expect("a mix is refused");
            assert!(
                why.contains("61 with 14") && why.contains("65 with 15"),
                "{obs} / {actions}: {why}"
            );
        }
        // One width alone is judged on its own: absence is still not evidence.
        assert_eq!(
            manifest(serde_json::json!({ "obs_len": 65 })).incompatibility(here()),
            None
        );
    }

    /// The model-API rule from `updater-design.md` §5.5, finally doing something: a policy needing
    /// a newer daemon is refused with the remedy in it, and an older one still loads.
    #[test]
    fn a_policy_needing_a_newer_daemon_says_so() {
        let newer = manifest(serde_json::json!({ "model_api": 2 }));
        let why = newer.incompatibility(here()).expect("refused");
        assert!(why.contains("update the daemon"), "{why}");

        let older = manifest(serde_json::json!({ "model_api": 1 }));
        assert_eq!(older.incompatibility(Expectations::here(Some(2))), None);
    }

    /// A policy for a newer contract is refused on the API before its shapes: a future layout's
    /// widths are unknown here, and the remedy is the daemon, not the export. A mouth-family
    /// manifest (API 3) loads on this daemon.
    #[test]
    fn the_model_api_is_judged_before_the_shapes() {
        let future =
            manifest(serde_json::json!({ "model_api": 4, "obs_len": 70, "action_len": 16 }));
        let why = future
            .incompatibility(Expectations::here(Some(3)))
            .expect("refused");
        assert!(
            why.contains("update the daemon") && !why.contains("70"),
            "{why}"
        );

        let mouth =
            manifest(serde_json::json!({ "model_api": 3, "obs_len": 65, "action_len": 15 }));
        assert_eq!(mouth.incompatibility(Expectations::here(Some(3))), None);
    }

    /// **The mouth owner is a claim like the widths.** Absent or `robot` is what every manifest
    /// to date means; `policy` is fine on a network with a mouth output and refused on one
    /// without; anything else is no owner this robot knows.
    #[test]
    fn the_mouth_owner_is_checked_against_the_actions() {
        for owner in [None, Some("robot")] {
            let m = manifest(serde_json::json!({
                "obs_len": 65, "action_len": 15, "mouth": owner,
            }));
            assert_eq!(m.incompatibility(here()), None, "{owner:?}");
        }
        let owned = manifest(serde_json::json!({
            "obs_len": 65, "action_len": 15, "mouth": "policy",
        }));
        assert_eq!(owned.incompatibility(here()), None);
        let legacy = manifest(serde_json::json!({
            "obs_len": 61, "action_len": 14, "mouth": "policy",
        }));
        assert!(
            legacy
                .incompatibility(here())
                .unwrap()
                .contains("drives the mouth")
        );
        let unknown = manifest(serde_json::json!({ "mouth": "daemon" }));
        assert!(unknown.incompatibility(here()).unwrap().contains("daemon"));
    }

    /// A policy published for a different robot is not this robot's to run.
    #[test]
    fn a_policy_for_another_robot_is_refused() {
        let m = manifest(serde_json::json!({ "robot": { "model": "reachy" } }));
        assert!(m.incompatibility(here()).unwrap().contains("reachy"));
    }

    /// **Absence is not evidence.** A repo with no manifest, or one that omits the fields we act
    /// on, must not be refused — most of the Hub follows no convention of ours, and the shape gate
    /// at load was always going to be the real check.
    #[test]
    fn a_manifest_that_claims_nothing_refuses_nothing() {
        assert_eq!(PolicyManifest::default().incompatibility(here()), None);
        let sparse = manifest(serde_json::json!({ "name": "something", "unknown_field": 3 }));
        assert_eq!(sparse.incompatibility(here()), None);
    }

    /// **The Hub returns tags in no useful order, and this is the order it actually returned.**
    ///
    /// `v3, v1, v2` for `pollen-robotics/microduck-policies`, with no dates on any of them. The
    /// rule used to be "the list, reversed", which made v2 the newest and had a board report
    /// "newest v2 — up to date" while listing v3 underneath it.
    #[test]
    fn the_newest_tag_is_the_highest_version_not_the_first_listed() {
        let mut tags = vec!["v3".to_string(), "v1".to_string(), "v2".to_string()];
        tags.sort_by(|a, b| match (version_of(a), version_of(b)) {
            (Some(a), Some(b)) => b.cmp(&a),
            (Some(_), None) => std::cmp::Ordering::Less,
            (None, Some(_)) => std::cmp::Ordering::Greater,
            (None, None) => std::cmp::Ordering::Equal,
        });
        assert_eq!(tags, ["v3", "v2", "v1"]);
    }

    /// Numbers compare as numbers, so a repo that gets past nine does not go backwards.
    #[test]
    fn ten_is_newer_than_nine() {
        assert!(version_of("v10") > version_of("v9"));
        assert!(version_of("v1.2.0") > version_of("v1.1.9"));
        assert_eq!(version_of("v3"), Some([3].to_vec()));
    }

    /// A tag that is not a version is never the newest, so `policy update` with no argument
    /// cannot land on somebody's scratch tag. Naming it explicitly still works.
    #[test]
    fn a_name_that_is_not_a_version_is_never_newest() {
        assert_eq!(version_of("experimental"), None);
        assert_eq!(version_of("v2-rc"), None, "not a plain version either");

        let mut tags = ["experimental", "v1", "v2"].map(str::to_owned);
        tags.sort_by(|a, b| match (version_of(a), version_of(b)) {
            (Some(a), Some(b)) => b.cmp(&a),
            (Some(_), None) => std::cmp::Ordering::Less,
            (None, Some(_)) => std::cmp::Ordering::Greater,
            (None, None) => std::cmp::Ordering::Equal,
        });
        assert_eq!(tags.first().unwrap(), "v2");
        assert_eq!(
            tags.iter().find(|t| version_of(t).is_some()).unwrap(),
            "v2",
            "and the selection skips it even if it sorted first"
        );
    }

    /// Origin is the org, and nothing else.
    #[test]
    fn origin_is_decided_by_the_org() {
        assert_eq!(
            origin_of_repo("pollen-robotics/microduck-policies"),
            "official"
        );
        assert_eq!(
            origin_of_repo("RemiFabre/microduck-flamingo-cycle"),
            "community"
        );
        // Not a prefix match: an org that merely starts the same way is somebody else.
        assert_eq!(origin_of_repo("pollen-robotics-fake/x"), "community");
        assert_eq!(origin_of_repo("nonsense"), "community");
    }

    /// With community policies off, a stranger's repo is refused before anything is requested —
    /// the library is not even created — and the refusal says how to turn them on.
    #[tokio::test]
    async fn a_community_fetch_is_refused_unless_allowed() {
        let tmp = tempfile::tempdir().unwrap();
        let library = tmp.path().join("library");
        let err = fetch(
            &library,
            false,
            "RemiFabre/microduck-flamingo-cycle",
            None,
            None,
            Expectations::here(None),
            None,
        )
        .await
        .expect_err("community is off");

        assert!(matches!(err, Error::CommunityPoliciesOff(_)), "{err:?}");
        assert_eq!(err.code(), crate::proto::code::PERMISSION_DENIED);
        let message = err.to_string();
        assert!(message.contains("allow_community = true"), "{message}");
        assert!(message.contains("robotctl configure"), "{message}");
        assert!(!library.exists(), "nothing was written");
    }

    /// The shape check still comes first: `nonsense` is not a repo at all, and saying it is a
    /// community one would send the reader to the wrong setting.
    #[tokio::test]
    async fn a_malformed_repo_is_malformed_before_it_is_community() {
        let tmp = tempfile::tempdir().unwrap();
        let err = fetch(
            tmp.path(),
            false,
            "nonsense",
            None,
            None,
            Expectations::here(None),
            None,
        )
        .await
        .expect_err("not org/name");
        assert!(err.to_string().contains("not an org/name repo"), "{err}");
    }

    /// One `.onnx` is the answer, and it is the answer for every microduck policy published so
    /// far — they all carry a single `policy.onnx` beside a README and a manifest.
    #[test]
    fn the_sole_policy_in_a_repo_is_the_one_to_take() {
        let files = vec![
            ".gitattributes".to_string(),
            "README.md".to_string(),
            "manifest.json".to_string(),
            "policy.onnx".to_string(),
        ];
        assert_eq!(sole_policy(&files, "org/x").unwrap(), "policy.onnx");
    }

    /// Several is a refusal naming them, not a guess. Picking wrong here means running the wrong
    /// network on a real robot, which is not a coin to toss.
    #[test]
    fn a_repo_with_several_policies_asks_which() {
        let files = vec!["walk.onnx".to_string(), "run.onnx".to_string()];
        let why = sole_policy(&files, "org/x").unwrap_err().to_string();
        assert!(
            why.contains("walk.onnx") && why.contains("run.onnx"),
            "{why}"
        );
        assert!(why.contains("<file>"), "and how to say which: {why}");

        let none: Vec<String> = vec!["README.md".to_string()];
        assert!(
            sole_policy(&none, "org/x")
                .unwrap_err()
                .to_string()
                .contains("no .onnx")
        );
    }

    /// A board with nothing installed has no repo to ask about, and says so rather than inventing
    /// one — the repo is a property of the set, not of this daemon.
    ///
    /// **And it is not a network failure.** Reporting it through `unreachable` made a board whose
    /// only fault was having no set yet print "the Hub could not be reached", which sent the
    /// reader after a problem that did not exist.
    #[tokio::test]
    async fn a_board_with_no_set_is_not_a_hub_that_cannot_be_reached() {
        let tmp = tempfile::tempdir().unwrap();
        let result = check(tmp.path()).await;
        assert!(result.repo.is_none());
        assert!(result.installed.is_none());
        assert!(
            result.unreachable.is_none(),
            "nothing installed is not a network problem: {:?}",
            result.unreachable
        );
    }

    /// A set whose provenance record is missing still counts as installed, and the version comes
    /// from the directory name — which is the shape of a board seeded before the record existed.
    /// The seeder back-fills it, but this must not report "nothing installed" in the meantime.
    #[test]
    fn a_set_without_a_record_is_still_a_set_on_disk() {
        let tmp = tempfile::tempdir().unwrap();
        let root = tmp.path();
        std::fs::create_dir_all(root.join("releases/seed-v1")).unwrap();
        std::fs::write(root.join("releases/seed-v1/alpha_walking.onnx"), "w").unwrap();
        swap_current(root, "seed-v1").unwrap();

        assert!(installed(root).is_none(), "no record, so no repo to name");
        assert_eq!(
            installed_files(root),
            vec!["alpha_walking.onnx".to_string()],
            "but the policies are plainly there"
        );
    }
}

// ── the community library ────────────────────────────────────────────────────
//
// One policy, from any Hub repo, into a slot. Separate from the official set above and
// deliberately so: a set is nine files that version together and fill every slot, and this is one
// file somebody wants to try in one of them.
//
// Nothing here is signed, per `docs/design/policy-channel-design.md` §2. A policy is not a
// binary: `robotd` holds the only write handle to the bus behind joint clamps, a fall reflex and
// an intent deadman, and refuses any graph that is not obs[1,61] -> actions[1,14] while the robot
// is standing still. That sandbox is the boundary, not a signature.

/// Where fetched policies live. Outside every release directory, per `updater-design.md` §5.7 —
/// a policy somebody chose must survive an update and a rollback.
pub const LIBRARY_ROOT: &str = "/var/lib/robot/policies";

/// The org whose policies are "official". One constant: a robot that can be *told* which org to
/// trust has a badge that means nothing.
pub const OFFICIAL_ORG: &str = "pollen-robotics";

/// `"official"` or `"community"`, from the repo that published it.
pub fn origin_of_repo(repo: &str) -> &'static str {
    match repo.split_once('/') {
        Some((org, _)) if org == OFFICIAL_ORG => "official",
        _ => "community",
    }
}

/// What a repo's `manifest.json` says about the policy in it.
///
/// **Untrusted.** It is a stranger's description of a stranger's file, and every field is taken as
/// a claim rather than a fact. It is worth reading anyway: a policy that *says* it is 51-D can be
/// refused before 800 KB is downloaded and before the robot is asked to run it, which is a much
/// better error than the same refusal arriving at load. A manifest that lies is caught there, by
/// the check that has always been the real one.
///
/// The shape is the convention the published microduck policies already use, and everything is
/// optional because a repo is under no obligation to carry any of it.
#[derive(Debug, Clone, Default, serde::Deserialize)]
#[serde(default)]
pub struct PolicyManifest {
    /// Which revision of the convention wrote this. 1 is the official set's first shape, 2 the
    /// unified one `docs/policy-manifest.md` describes — a superset, so nothing is gated on it.
    pub schema_version: Option<u32>,
    pub name: Option<String>,
    pub description: Option<String>,
    /// `episodic`, `perpetual` or `scripted`: who supplies the ending.
    pub kind: Option<String>,
    /// Seconds the policy runs, for one that ends itself. The convention's field name.
    pub duration_s: Option<f64>,
    pub action_scale: Option<f64>,
    /// Seconds the policy needs to get back to `command.idle` from wherever it holds.
    ///
    /// Only a perpetual policy has one — an episodic policy is already back by the time its
    /// `duration_s` is up. It is what the daemon drives the idle command for before handing over
    /// to the gait, so that a robot holding a foot in the air is not simply let go of.
    pub unwind_s: Option<f64>,
    /// Whether holding the button chains another run.
    pub chain: bool,
    /// Seconds a scripted policy takes to settle after its flag flips.
    pub ramp_s: Option<f64>,
    /// `walk` or `roller`, for a policy that belongs to one drive mode.
    pub mode: Option<String>,
    /// `standing` or `seated`: the pose it starts from, and the only one the robot will start it
    /// in. Passed on verbatim — see [`crate::proto::PolicyFetchResult::entry_pose`].
    pub entry_pose: Option<String>,
    pub command: Option<ManifestCommand>,
    pub obs_len: Option<usize>,
    pub action_len: Option<usize>,
    /// Who writes the mouth servo: `policy` or `robot`, the robot when absent. The network's own
    /// ONNX metadata (`mouth`) is what `robotd` acts on; this is the same claim, checked before
    /// the download — `policy` on a network with no mouth output, or an owner nobody knows, is
    /// refused here as it would be at load.
    pub mouth: Option<String>,
    pub model_api: Option<u32>,
    pub robot: Option<ManifestRobot>,
}

/// The command block, as the published convention describes it.
///
/// `twist`, `head` and `body` are prose for a person — "flag: 0 = stand on two feet" — and are
/// not read. `idle` is the one machine-readable part and the one that matters: it is the command
/// that means "stop doing the thing", which is what a skill unwinds to.
#[derive(Debug, Clone, Default, serde::Deserialize)]
#[serde(default)]
pub struct ManifestCommand {
    /// How the daemon is meant to drive the twist: absent or `"constant"` (a skill), `"phase"`
    /// (a ground pick), `"posture_flag"` (a sit↔stand). Read so a client can refuse to make a
    /// one-shot of something the daemon has to drive itself.
    pub encoding: Option<String>,
    pub idle: Option<[f64; 3]>,
    /// Phase encoding: seconds per cycle, and where in it the move hands back.
    pub period_s: Option<f64>,
    pub end_phase: Option<f64>,
}

#[derive(Debug, Clone, Default, serde::Deserialize)]
#[serde(default)]
pub struct ManifestRobot {
    pub model: Option<String>,
}

/// What this robot expects of a policy.
///
/// A value rather than constants read in place, so the manifest check can be tested against
/// expectations that are not this board's. The defaults come from `duck_ipc_proto`, which is
/// where the shape contract is published precisely because it is a contract with whoever
/// publishes a policy — `duck_control` asserts at compile time that its own constants agree.
#[derive(Debug, Clone, Copy)]
pub struct Expectations {
    /// Every `(obs_len, action_len)` this robot runs. A pair, because the two widths only mean
    /// something together: 65 is fine and 14 is fine, and 65 with 14 is no policy this robot has.
    pub shapes: &'static [(usize, usize)],
    pub model_api: u32,
    pub robot_model: &'static str,
}

impl Expectations {
    /// What this daemon believes, with the model API the running `robotd` reports.
    ///
    /// `None` — an unreachable robot — takes the contract's own version rather than refusing
    /// everything: fetching a policy onto a board whose control loop is down is a reasonable
    /// thing to be doing, and the load will check it properly when the loop comes back.
    pub fn here(model_api: Option<u32>) -> Self {
        Self {
            shapes: &crate::proto::POLICY_SHAPES,
            model_api: model_api.unwrap_or(1),
            robot_model: crate::proto::ROBOT_MODEL,
        }
    }
}

impl PolicyManifest {
    /// Refuse a policy the manifest itself says will not work here.
    ///
    /// Only refuses on a claim that is *present and wrong*. A manifest with no `obs_len` is not
    /// evidence of anything, and refusing on absence would reject every repo that does not follow
    /// a convention nobody has published.
    pub fn incompatibility(&self, expected: Expectations) -> Option<String> {
        let widths = |pick: fn(&(usize, usize)) -> usize| {
            expected
                .shapes
                .iter()
                .map(|shape| pick(shape).to_string())
                .collect::<Vec<_>>()
                .join(" or ")
        };
        // The API first: a policy for a newer contract has shapes this daemon may not know,
        // and "update the daemon" is the answer, not "observation width 65".
        if let Some(api) = self.model_api
            && api > expected.model_api
        {
            return Some(format!(
                "it needs model API {api} and this daemon speaks {} — update the daemon first",
                expected.model_api
            ));
        }
        if let Some(obs) = self.obs_len
            && !expected.shapes.iter().any(|&(o, _)| o == obs)
        {
            return Some(format!(
                "its manifest says observation width {obs}, and this robot builds {}",
                widths(|s| s.0)
            ));
        }
        if let Some(actions) = self.action_len
            && !expected.shapes.iter().any(|&(_, a)| a == actions)
        {
            return Some(format!(
                "its manifest says {actions} actions, and this robot has {}",
                widths(|s| s.1)
            ));
        }
        if let (Some(obs), Some(actions)) = (self.obs_len, self.action_len)
            && !expected.shapes.contains(&(obs, actions))
        {
            let pairs: Vec<String> = expected
                .shapes
                .iter()
                .map(|(o, a)| format!("{o} with {a}"))
                .collect();
            return Some(format!(
                "its manifest says observation width {obs} with {actions} actions, and this robot \
                 runs {}",
                pairs.join(" or ")
            ));
        }
        match self.mouth.as_deref() {
            None | Some("robot") => {}
            Some("policy") => {
                if let Some(actions) = self.action_len
                    && actions != crate::proto::POLICY_MOUTH_ACTION_LEN
                {
                    return Some(format!(
                        "its manifest says the policy drives the mouth, and its {actions} actions \
                         have none for it"
                    ));
                }
            }
            Some(other) => {
                return Some(format!(
                    "its manifest says the mouth is driven by {other:?}, and this robot knows \
                     \"policy\" or \"robot\""
                ));
            }
        }
        if let Some(model) = self.robot.as_ref().and_then(|r| r.model.as_deref())
            && !model.eq_ignore_ascii_case(expected.robot_model)
        {
            return Some(format!(
                "it is for a {model}, and this is a {}",
                expected.robot_model
            ));
        }
        None
    }
}

/// Everything in a repo revision, as the Hub lists it.
async fn tree(client: &reqwest::Client, repo: &str, revision: &str) -> Result<Vec<String>, Error> {
    let url = format!("https://huggingface.co/api/models/{repo}/tree/{revision}");
    let bytes = http::get_bytes(client, &url, None).await?;
    let listing: serde_json::Value = serde_json::from_slice(&bytes)
        .map_err(|e| Error::Network(format!("listing {repo}@{revision}: {e}")))?;
    Ok(listing
        .as_array()
        .map(|files| {
            files
                .iter()
                .filter_map(|f| f.get("path")?.as_str().map(str::to_owned))
                .collect()
        })
        .unwrap_or_default())
}

/// The commit a revision points at, so a moving branch can be noticed later.
async fn commit_of(client: &reqwest::Client, repo: &str, revision: &str) -> Option<String> {
    let url = format!("https://huggingface.co/api/models/{repo}/revision/{revision}");
    let bytes = http::get_bytes(client, &url, None).await.ok()?;
    let info: serde_json::Value = serde_json::from_slice(&bytes).ok()?;
    info.get("sha")?.as_str().map(str::to_owned)
}

/// Pick the policy file out of a repo listing.
///
/// Exactly one `.onnx` is the answer, and it is the answer for every microduck policy published
/// so far — they all carry a single `policy.onnx`. Several is a refusal naming them rather than a
/// guess: choosing wrong here means running the wrong network on a real robot.
fn sole_policy(files: &[String], repo: &str) -> Result<String, Error> {
    let mut candidates: Vec<&String> = files.iter().filter(|f| f.ends_with(".onnx")).collect();
    candidates.sort();
    match candidates.len() {
        1 => Ok(candidates[0].clone()),
        0 => Err(Error::Network(format!("{repo} has no .onnx in it"))),
        _ => Err(Error::Network(format!(
            "{repo} has {} policies — name one with `<repo>:<file>`: {}",
            candidates.len(),
            candidates
                .iter()
                .map(|c| c.as_str())
                .collect::<Vec<_>>()
                .join(", ")
        ))),
    }
}

/// Fetch one policy into the library and say what it turned out to be.
///
/// `allow_community` is `[policy] allow_community` in `robotd.toml`: without it, a repo outside
/// [`OFFICIAL_ORG`] is refused before anything is requested.
pub async fn fetch(
    library: &Path,
    allow_community: bool,
    repo: &str,
    revision: Option<&str>,
    file: Option<&str>,
    expected: Expectations,
    in_use: Option<&[String]>,
) -> Result<crate::proto::PolicyFetchResult, Error> {
    // A repo is `org/name`, and nothing else. Checked before it is pasted into a URL and before
    // any of it becomes a directory name.
    let Some((org, name)) = repo.split_once('/') else {
        return Err(Error::Network(format!("{repo} is not an org/name repo")));
    };
    for part in [org, name] {
        if part.is_empty() || part.contains(['.', '/', '\\']) {
            return Err(Error::Network(format!("{repo} is not an org/name repo")));
        }
    }
    // After the shape check, so a malformed repo gets the error that says so; before the first
    // request, so a refusal costs nothing and is the same answer offline.
    if !allow_community && origin_of_repo(repo) != "official" {
        return Err(Error::CommunityPoliciesOff(repo.to_owned()));
    }
    let revision = revision.unwrap_or("main");
    if revision.contains(['/', '\\']) || revision.starts_with('.') {
        return Err(Error::Network(format!("{revision} is not a revision")));
    }

    let client = http::client()?;

    // The manifest first, so a policy that says it cannot work here costs one small request
    // rather than a download and a refusal from the control loop.
    let manifest_url = format!("https://huggingface.co/{repo}/resolve/{revision}/manifest.json");
    let manifest: PolicyManifest = match http::get_bytes(&client, &manifest_url, None).await {
        Ok(bytes) => serde_json::from_slice(&bytes).unwrap_or_default(),
        // No manifest is not a fault. Plenty of repos will not have one, and the shape gate at
        // load is the check that was always going to decide this.
        Err(_) => PolicyManifest::default(),
    };
    if let Some(why) = manifest.incompatibility(expected) {
        return Err(Error::Network(format!(
            "{repo} will not run on this robot: {why}"
        )));
    }

    let file = match file {
        Some(file) => {
            if file.contains('/') || file.starts_with('.') || !file.ends_with(".onnx") {
                return Err(Error::Network(format!("{file} is not a policy file name")));
            }
            file.to_owned()
        }
        // The listing's path, checked the same way a caller-supplied name is: a `.onnx` under a
        // subdirectory is a repo layout this cannot install, and saying so beats an ENOENT from
        // a staging path whose parent was never created.
        None => {
            let file = sole_policy(&tree(&client, repo, revision).await?, repo)?;
            if file.contains('/') {
                return Err(Error::Network(format!(
                    "{repo}'s only policy is {file}, which is not at the top of the repo — \
                     name it with `<repo>:<file>` if that is really the one"
                )));
            }
            file
        }
    };

    let dir = library.join(org).join(name).join(revision);
    std::fs::create_dir_all(&dir).map_err(|e| Error::Io {
        path: dir.clone(),
        source: e,
    })?;

    // Staged beside the destination, so a download interrupted halfway is never a file a slot
    // could be pointed at.
    let staged = dir.join(format!("{file}.part"));
    let (progress, mut drain) = tokio::sync::mpsc::unbounded_channel();
    tokio::spawn(async move { while drain.recv().await.is_some() {} });
    let url = format!("https://huggingface.co/{repo}/resolve/{revision}/{file}");
    http::download_to(&client, &url, &staged, None, &progress)
        .await
        .inspect_err(|_| {
            let _ = std::fs::remove_file(&staged);
        })?;
    let path = dir.join(&file);
    std::fs::rename(&staged, &path).map_err(|e| Error::Io {
        path: path.clone(),
        source: e,
    })?;

    prune_library(&library.join(org).join(name), revision, in_use);

    let commit = commit_of(&client, repo, revision).await;
    let record = format!(
        "repo={repo}\nversion={revision}\ncommit={}\nfile={file}\nfetched={}\n",
        commit.as_deref().unwrap_or("unknown"),
        now_utc(),
    );
    let _ = std::fs::write(dir.join(SOURCE_FILE), record);

    Ok(crate::proto::PolicyFetchResult {
        path: path.display().to_string(),
        repo: repo.to_owned(),
        revision: revision.to_owned(),
        commit,
        file,
        origin: origin_of_repo(repo).to_owned(),
        name: manifest.name,
        description: manifest.description,
        kind: manifest.kind,
        duration_s: manifest.duration_s,
        action_scale: manifest.action_scale,
        unwind_s: manifest.unwind_s,
        idle: manifest.command.as_ref().and_then(|c| c.idle),
        encoding: manifest.command.as_ref().and_then(|c| c.encoding.clone()),
        chain: manifest.chain,
        schema_version: manifest.schema_version,
        entry_pose: manifest.entry_pose,
    })
}

/// Seconds since the epoch, in the `@<secs>` form `date -d` and `systemd-analyze` both read.
///
/// Not RFC-3339, deliberately: rendering one means a date library or a hand-rolled civil-calendar
/// conversion, for a field nothing parses. The seeder writes a real timestamp because `date` is
/// already there; this is the same fact in the form that costs nothing.
fn now_utc() -> String {
    let secs = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map(|d| d.as_secs())
        .unwrap_or(0);
    format!("@{secs}")
}

/// How many revisions of one repo the library keeps.
///
/// **The library is the one directory here that nothing tidied.** Every `policy load <org/repo>`
/// leaves ~800 KB behind for good, and both the command and `policy.fetch` behind it are served
/// over BLE and WebRTC — where §4 of `remote-webrtc.md` says any LAN peer inherits them. A robot
/// whose eMMC fills up stops being a robot, and nothing about trying gaits should be able to do
/// that.
///
/// Two, matching the official sets: the one just fetched and the one before it, so going back to
/// the revision you just left is still a local operation.
const LIBRARY_REVISIONS_KEPT: usize = 2;

/// Drop older revisions of the repo just fetched, keeping what the robot is using.
///
/// **`in_use` is the whole safety of this**, and `None` means "could not ask" rather than
/// "nothing" — a silent `robotd` is exactly the robot whose gait must not be deleted while it is
/// down. The caller passes what `robot.policies` and `robot.skills` answered, so a policy filling
/// a slot or answering to a name is kept however old it is.
///
/// Per repo rather than across the library: a person trying two gaits alternately is not asking
/// to lose the third one they fetched last week from somewhere else.
///
/// Best effort, like [`prune`]. A revision that will not delete is disk space, not a failed
/// fetch, and undoing a good fetch over it would be the wrong trade.
fn prune_library(repo_dir: &Path, keep: &str, in_use: Option<&[String]>) {
    let Some(in_use) = in_use else {
        tracing::debug!(
            dir = %repo_dir.display(),
            "not pruning the policy library: the robot did not say what it is using"
        );
        return;
    };
    let Ok(entries) = std::fs::read_dir(repo_dir) else {
        return;
    };
    // Newest first, by the mtime the fetch left on the directory.
    let mut revisions: Vec<(std::time::SystemTime, std::path::PathBuf, String)> = entries
        .flatten()
        .filter(|e| e.file_type().is_ok_and(|t| t.is_dir()))
        .filter_map(|e| {
            let name = e.file_name().to_string_lossy().into_owned();
            let modified = e.metadata().ok()?.modified().ok()?;
            Some((modified, e.path(), name))
        })
        .collect();
    revisions.sort_by_key(|(modified, _, _)| std::cmp::Reverse(*modified));

    let mut kept = 0;
    for (_, path, name) in revisions {
        let used = in_use
            .iter()
            .any(|p| std::path::Path::new(p).starts_with(&path));
        if name == keep || used {
            continue;
        }
        kept += 1;
        if kept < LIBRARY_REVISIONS_KEPT {
            continue;
        }
        if let Err(e) = std::fs::remove_dir_all(&path) {
            tracing::warn!(revision = %name, error = %e, "could not remove an old policy");
        }
    }
}

/// The Hub, for [`follow`]. A parameter of [`follow_at`] so a test can stand one in.
const HUB: &str = "https://huggingface.co";

/// What [`follow`] found.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Followed {
    /// The commit now in the library.
    pub commit: String,
    /// The one it replaced, when something was there and it moved; `None` when nothing moved.
    pub previous: Option<String>,
    /// Nothing was there before.
    pub first: bool,
}

impl Followed {
    /// Whether the files moved — what decides whether `robotd` is asked to reload.
    pub fn changed(&self) -> bool {
        self.first || self.previous.is_some()
    }
}

/// The commit a library directory's `.source` records, as [`fetch`] and [`follow`] write it.
fn recorded_commit(dir: &Path) -> Option<String> {
    let text = std::fs::read_to_string(dir.join(SOURCE_FILE)).ok()?;
    text.lines()
        .find_map(|line| line.strip_prefix("commit="))
        .map(str::trim)
        .filter(|c| !c.is_empty() && *c != "unknown")
        .map(str::to_owned)
}

/// Bring one [`robotd_params::FollowedModel`] to its repo's newest commit, in the library.
///
/// **The detectors' arrangement, for the models that live in the library** — the footstep pair
/// and the object grasp. One small request when nothing changed (the branch's commit, compared
/// with the one `.source` records) and nothing written; otherwise every file of that commit is
/// downloaded beside the directory first and moved in only once all of them are whole, so
/// `robotd` never reads a policy from one commit and its planner from another. The repo's
/// `manifest.json` comes too when it has one: it is where a skill says how long it runs and what
/// it may be asked.
///
/// The layout is [`fetch`]'s (`<repo>/main/`), so `robotctl policy fetch <repo>:<file>` and this
/// write the same place and agree on what is there.
///
/// A commit whose manifest says it will not run here — another observation width, a newer model
/// API — is refused before anything moves, the check `robotctl policy add` makes: a skill that
/// will not load keeps `robotd` from building its controller at all.
pub async fn follow(
    library: &Path,
    model: &robotd_params::FollowedModel,
    expected: Expectations,
) -> Result<Followed, Error> {
    follow_at(HUB, library, model.repo, model.files, expected).await
}

async fn follow_at(
    hub: &str,
    library: &Path,
    repo: &str,
    files: &[&str],
    expected: Expectations,
) -> Result<Followed, Error> {
    let revision = robotd_params::FOLLOWED_REVISION;
    let client = http::client()?;
    let url = format!("{hub}/api/models/{repo}/revision/{revision}");
    let info: serde_json::Value =
        serde_json::from_slice(&http::get_bytes(&client, &url, None).await?)
            .map_err(|e| Error::Network(format!("reading {repo}@{revision}: {e}")))?;
    let commit = info
        .get("sha")
        .and_then(|sha| sha.as_str())
        .ok_or_else(|| Error::Network(format!("{repo}@{revision} has no commit")))?
        .to_owned();

    let dir = library.join(repo).join(revision);
    let recorded = recorded_commit(&dir);
    let whole = files.iter().all(|file| dir.join(file).is_file());
    let had_any = files.iter().any(|file| dir.join(file).is_file());
    if whole && recorded.as_deref() == Some(commit.as_str()) {
        return Ok(Followed {
            commit,
            previous: None,
            first: false,
        });
    }

    let parent = dir.parent().unwrap_or(library).to_path_buf();
    let staging = parent.join(format!(".staging-{revision}"));
    let _ = std::fs::remove_dir_all(&staging);
    std::fs::create_dir_all(&staging).map_err(|e| Error::Io {
        path: staging.clone(),
        source: e,
    })?;
    let fetched = fetch_commit(&client, hub, repo, &commit, files, &staging)
        .await
        .and_then(|()| {
            let Ok(text) = std::fs::read(staging.join(MANIFEST_FILE)) else {
                return Ok(());
            };
            let manifest: PolicyManifest = serde_json::from_slice(&text).unwrap_or_default();
            match manifest.incompatibility(expected) {
                Some(why) => Err(Error::Network(format!(
                    "{repo}@{commit} will not run on this robot: {why}"
                ))),
                None => Ok(()),
            }
        });
    if let Err(e) = fetched {
        let _ = std::fs::remove_dir_all(&staging);
        return Err(e);
    }

    std::fs::create_dir_all(&dir).map_err(|e| Error::Io {
        path: dir.clone(),
        source: e,
    })?;
    let manifest = staging.join(MANIFEST_FILE).is_file();
    for name in files
        .iter()
        .copied()
        .chain(manifest.then_some(MANIFEST_FILE))
    {
        std::fs::rename(staging.join(name), dir.join(name)).map_err(|e| Error::Io {
            path: dir.join(name),
            source: e,
        })?;
    }
    let _ = std::fs::remove_dir_all(&staging);
    let record = format!(
        "repo={repo}\nversion={revision}\ncommit={commit}\nfiles={}\nfetched={}\n",
        files.join(","),
        now_utc(),
    );
    let _ = std::fs::write(dir.join(SOURCE_FILE), record);

    let first = recorded.is_none() && !had_any;
    Ok(Followed {
        previous: (!first).then(|| recorded.unwrap_or_else(|| "unknown".to_owned())),
        first,
        commit,
    })
}

/// Every file of `repo` at `commit` into `staging`, and its `manifest.json` when it has one.
///
/// At the commit, not the branch: a push landing between two files would otherwise make a pair
/// from two trainings.
async fn fetch_commit(
    client: &reqwest::Client,
    hub: &str,
    repo: &str,
    commit: &str,
    files: &[&str],
    staging: &Path,
) -> Result<(), Error> {
    let (progress, mut drain) = tokio::sync::mpsc::unbounded_channel();
    tokio::spawn(async move { while drain.recv().await.is_some() {} });
    for file in files {
        let url = format!("{hub}/{repo}/resolve/{commit}/{file}");
        tracing::info!(%repo, %commit, %file, "library: downloading");
        let bytes = http::download_to(client, &url, &staging.join(file), None, &progress).await?;
        tracing::info!(%repo, %file, bytes, "library: downloaded");
    }
    let url = format!("{hub}/{repo}/resolve/{commit}/{MANIFEST_FILE}");
    if let Some(manifest) = http::get_bytes_if_found(client, &url, None).await? {
        std::fs::write(staging.join(MANIFEST_FILE), manifest).map_err(|e| Error::Io {
            path: staging.join(MANIFEST_FILE),
            source: e,
        })?;
    }
    Ok(())
}

/// Remove the library copies of the repos `model` replaced, once nothing runs them.
///
/// `in_use` is what `robotd` says it runs; `None` — it did not answer — removes nothing, the
/// rule [`prune_library`] keeps. Returns what was removed. Best effort: a copy that cannot go is
/// disk space, said in the journal.
pub fn remove_superseded(
    library: &Path,
    model: &robotd_params::FollowedModel,
    in_use: Option<&[String]>,
) -> Vec<PathBuf> {
    let Some(in_use) = in_use else {
        return Vec::new();
    };
    // Only once the replacement is whole: never leave a robot with neither.
    if !model.files.iter().all(|file| {
        library
            .join(model.repo)
            .join(robotd_params::FOLLOWED_REVISION)
            .join(file)
            .is_file()
    }) {
        return Vec::new();
    }
    let mut removed = Vec::new();
    for repo in model.superseded {
        let dir = library.join(repo);
        if !dir.is_dir() || in_use.iter().any(|p| Path::new(p).starts_with(&dir)) {
            continue;
        }
        match std::fs::remove_dir_all(&dir) {
            Ok(()) => removed.push(dir),
            Err(e) => {
                tracing::warn!(dir = %dir.display(), error = %e, "could not remove a replaced model")
            }
        }
    }
    removed
}

/// Hub models matching a query, with what each one says about itself.
///
/// No tag filter yet: `microduck` in the name is what the published policies have in common, and
/// a tag is something to add once there is something to tag. Every field is the publisher's.
///
/// **`full=true`, because the file list is what names the video.** It costs a larger reply — 25
/// hits with their siblings is tens of kilobytes, well inside the metadata cap — and it saves a
/// tree listing per repo, which is the request nobody should be making 25 of. The description is
/// not in that reply and cannot be: it lives in each repo's `manifest.json`, so it is one small
/// GET per repo that has one, which [`describe`] bounds.
pub async fn search(query: &str) -> Result<crate::proto::PolicySearchResult, Error> {
    let client = http::client()?;
    let encoded: String = query
        .chars()
        .filter(|c| c.is_alphanumeric() || matches!(c, '-' | '_' | ' '))
        .map(|c| if c == ' ' { '+' } else { c })
        .collect();
    let url = format!("https://huggingface.co/api/models?search={encoded}&limit=25&full=true");
    let bytes = http::get_bytes(&client, &url, None).await?;
    let hits: serde_json::Value = serde_json::from_slice(&bytes)
        .map_err(|e| Error::Network(format!("searching for {query}: {e}")))?;

    let mut models: Vec<crate::proto::PolicySearchHit> = Vec::new();
    // The repos worth one GET each, gathered here rather than re-derived: whether a manifest
    // exists is in the file list and nowhere on the wire, so this is the only place that knows.
    let mut with_manifest: Vec<String> = Vec::new();
    for model in hits.as_array().unwrap_or(&Vec::new()) {
        let Some(id) = model.get("modelId").and_then(|v| v.as_str()) else {
            continue;
        };
        let id = id.to_owned();
        let files = siblings_of(model);
        if files.iter().any(|f| f == MANIFEST_FILE) {
            with_manifest.push(id.clone());
        }
        models.push(crate::proto::PolicySearchHit {
            preview: preview_in(&files)
                .map(|path| format!("https://huggingface.co/{id}/resolve/main/{path}")),
            origin: origin_of_repo(&id).to_owned(),
            id,
            likes: model.get("likes").and_then(|v| v.as_u64()),
            downloads: model.get("downloads").and_then(|v| v.as_u64()),
            description: None,
        });
    }

    describe(&client, &mut models, with_manifest).await;
    Ok(crate::proto::PolicySearchResult { models })
}

/// The file names one search hit carries, as `full=true` lists them.
fn siblings_of(model: &serde_json::Value) -> Vec<String> {
    model
        .get("siblings")
        .and_then(|s| s.as_array())
        .map(|files| {
            files
                .iter()
                .filter_map(|f| f.get("rfilename")?.as_str().map(str::to_owned))
                .collect()
        })
        .unwrap_or_default()
}

/// Fill in each hit's description from its `manifest.json`, for as long as that is worth waiting.
///
/// **Bounded three ways, because this is the one place a search fans out.** Only repos whose file
/// list actually holds a manifest are asked, so a search matching 25 unrelated models makes no
/// requests at all; [`MANIFESTS_AT_ONCE`] are in flight at a time; and the whole thing gives up at
/// [`DESCRIBE_BUDGET`], keeping whatever arrived. Hugging Face rate-limits by address, and the
/// address is shared with whoever is using the Hub from the same network — a search is not worth
/// spending somebody's browser session on.
///
/// Nothing here fails the search. A description is a nicety on a line that was useful without it,
/// so an unreadable manifest, a slow mirror and a repo that never had one all read as `None`.
async fn describe(
    client: &reqwest::Client,
    models: &mut [crate::proto::PolicySearchHit],
    wanted: Vec<String>,
) {
    use futures_util::StreamExt;

    if wanted.is_empty() {
        return;
    }

    let deadline = tokio::time::Instant::now() + DESCRIBE_BUDGET;
    let mut described: std::collections::HashMap<String, String> = std::collections::HashMap::new();
    let mut pending = futures_util::stream::iter(wanted.into_iter().map(|id| {
        let client = client.clone();
        async move {
            let description = description_of(&client, &id).await;
            (id, description)
        }
    }))
    .buffer_unordered(MANIFESTS_AT_ONCE);

    // `timeout_at` on each arrival rather than around the whole stream: a budget that drops the
    // stream would throw away the descriptions that did arrive, and a partial list is the point —
    // the first hits are the ones a reader looks at.
    while let Ok(Some((id, description))) = tokio::time::timeout_at(deadline, pending.next()).await
    {
        if let Some(description) = description {
            described.insert(id, description);
        }
    }
    drop(pending);

    for model in models.iter_mut() {
        model.description = described.remove(&model.id);
    }
}

/// One repo's `description`, or `None` for every way there might not be one.
///
/// **One line, and a bounded one.** The manifest calls this field one line and the published ones
/// are, but it is a stranger's string and this one ends up on a line in a list of twenty-five —
/// a publisher who pastes an essay, or a newline, would otherwise reformat somebody else's
/// listing. Cut rather than refused: the first sentence of an over-long description is still the
/// most useful thing on the line.
async fn description_of(client: &reqwest::Client, repo: &str) -> Option<String> {
    let url = format!("https://huggingface.co/{repo}/resolve/main/{MANIFEST_FILE}");
    let bytes = http::get_bytes(client, &url, None).await.ok()?;
    let manifest: PolicyManifest = serde_json::from_slice(&bytes).ok()?;
    let description = manifest.description?;
    Some(one_line(&description)).filter(|d| !d.is_empty())
}

/// The first line of an untrusted description, cut to [`DESCRIPTION_LIMIT`] characters.
///
/// Characters rather than bytes, because the cut has to land on a boundary and a description is as
/// likely to be French as English.
fn one_line(description: &str) -> String {
    let line = description.lines().next().unwrap_or_default().trim();
    match line.char_indices().nth(DESCRIPTION_LIMIT) {
        None => line.to_owned(),
        Some((cut, _)) => format!("{}…", line[..cut].trim_end()),
    }
}

/// The video to show beside a policy, out of everything the repo carries.
///
/// **A convention rather than a declared field**, and deliberately the same one the policy
/// playground reads: publishers are already putting a clip at `media/preview.mp4`, and a manifest
/// field would ask every one of them to say again what the path already says. If the convention
/// ever turns out to be ambiguous in a way this order cannot settle, a `preview` field in the
/// manifest is the way out and this function is where it would be preferred.
///
/// The order is most-deliberate first: the agreed path, then the same file at the root, then
/// anything called `preview` in a directory, then any video at all, then a GIF. Ties break on the
/// shallowest path and then the shortest name, so a repo carrying one clip per variant
/// (`10cm/preview.mp4`, `100cm/preview.mp4`) gets a stable answer instead of whichever the Hub
/// happened to list first.
fn preview_in(files: &[String]) -> Option<&String> {
    const VIDEO: [&str; 3] = [".mp4", ".webm", ".mov"];

    fn ends_with_any(file: &str, endings: &[&str]) -> bool {
        let lower = file.to_lowercase();
        endings.iter().any(|ending| lower.ends_with(ending))
    }
    /// Shallowest, then shortest, then alphabetical — a total order, so two runs agree.
    fn best(mut candidates: Vec<&String>) -> Option<&String> {
        candidates.sort_by(|a, b| {
            (a.matches('/').count(), a.len(), a.as_str()).cmp(&(
                b.matches('/').count(),
                b.len(),
                b.as_str(),
            ))
        });
        candidates.into_iter().next()
    }
    fn named_preview(file: &str) -> bool {
        file.rsplit('/')
            .next()
            .is_some_and(|name| name.to_lowercase().starts_with("preview"))
    }

    if let Some(exact) = files.iter().find(|f| f.as_str() == "media/preview.mp4") {
        return Some(exact);
    }
    if let Some(exact) = files.iter().find(|f| f.as_str() == "preview.mp4") {
        return Some(exact);
    }
    let videos = || files.iter().filter(|f| ends_with_any(f, &VIDEO));
    if let Some(found) = best(videos().filter(|f| named_preview(f)).collect()) {
        return Some(found);
    }
    if let Some(found) = best(videos().collect()) {
        return Some(found);
    }
    best(
        files
            .iter()
            .filter(|f| ends_with_any(f, &[".gif"]))
            .collect(),
    )
}
