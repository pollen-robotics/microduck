//! `chorale.download` and `chorale.remove`: pieces for the duck chorale, from a Hugging Face
//! dataset onto this robot.
//!
//! Here because this is the daemon with a network stack and the Hub token; `robotd`, which sings
//! them, reads the directory they land in. What a piece's id is and what counts as singable live
//! in `sounds::chorale::library`, which both daemons link — so the half that stores a file and the
//! half that sings it cannot disagree about either.
//!
//! A file that will not sing is refused *here*, before it is stored, with the reason — not stored
//! and then silently skipped by `robotd`, where nobody would see why.

use std::path::Path;

use sounds::chorale::library;

use crate::proto;
use crate::source::http;

/// Download `params` into `dir` and say what arrived.
pub async fn download(
    dir: &Path,
    params: &proto::ChoraleDownloadParams,
) -> Result<proto::ChoralePiece, proto::Error> {
    let (org, name) = repo_parts(&params.repo)?;
    let revision = params.revision.as_deref().unwrap_or("main");
    if revision.is_empty() || revision.contains(['/', '\\']) || revision.starts_with('.') {
        return Err(invalid(format!("{revision} is not a revision")));
    }
    let repo = &params.repo;
    let client = http::client().map_err(|e| e.to_rpc_error())?;

    let file = match &params.file {
        Some(file) => {
            if file.contains(['/', '\\']) || file.starts_with('.') || !is_midi(file) {
                return Err(invalid(format!("{file} is not a MIDI file name")));
            }
            file.clone()
        }
        None => sole_midi(&tree(&client, repo, revision).await?, repo)?,
    };

    let url = format!("https://huggingface.co/datasets/{repo}/resolve/{revision}/{file}");
    let bytes = http::get_bytes(&client, &url, None)
        .await
        .map_err(|e| e.to_rpc_error())?;
    store(dir, org, name, &bytes, repo, revision, &file)
}

/// Check `bytes` and store them as `<org>--<name>.mid` in `dir`. Everything [`download`] does
/// after the network, so it can be tested without one.
pub fn store(
    dir: &Path,
    org: &str,
    name: &str,
    bytes: &[u8],
    repo: &str,
    revision: &str,
    file: &str,
) -> Result<proto::ChoralePiece, proto::Error> {
    let file_name = library::file_name(org, name);
    let stem = file_name
        .strip_suffix(&format!(".{}", library::EXTENSION))
        .unwrap_or(&file_name)
        .to_owned();
    let score = library::check(bytes, &stem).map_err(|why| {
        proto::Error::new(
            proto::code::INCOMPATIBLE,
            format!("{file} from {repo} is not a piece a duck can sing: {why}"),
        )
    })?;
    let id = library::piece_id(bytes);

    let existing = library::scan(dir).pieces;
    if let Some(other) = library::collision(&existing, id, &stem) {
        return Err(proto::Error::new(
            proto::code::INCOMPATIBLE,
            format!(
                "{repo} would be piece {id}, which {} already is on this robot — the beacon could \
                 not tell them apart. Remove it first: robotctl chorale remove {id}",
                other.name
            ),
        ));
    }
    let replaced = existing
        .iter()
        .find(|s| s.name == stem && s.id != id)
        .map(|s| s.id);

    std::fs::create_dir_all(dir).map_err(|e| io(dir, e))?;
    let path = dir.join(&file_name);
    // Staged under a name `scan` ignores, so `robotd` never reads half a file.
    let staged = dir.join(format!("{file_name}.part"));
    std::fs::write(&staged, bytes).map_err(|e| io(&staged, e))?;
    std::fs::rename(&staged, &path).map_err(|e| {
        let _ = std::fs::remove_file(&staged);
        io(&path, e)
    })?;
    tracing::info!(piece = id, name = %stem, %repo, %revision, "chorale: piece stored");

    Ok(proto::ChoralePiece {
        piece: id,
        name: stem,
        path: path.display().to_string(),
        repo: repo.to_owned(),
        revision: revision.to_owned(),
        file: file.to_owned(),
        parts: library::part_names(&score),
        bpm: score.bpm,
        duration_s: score.duration_s(),
        replaced,
        warnings: library::out_of_range(&score),
    })
}

/// Take downloaded piece `piece` out of `dir`.
pub fn remove(dir: &Path, piece: u8) -> Result<proto::ChoralePiece, proto::Error> {
    if !library::is_downloaded(piece) {
        return Err(invalid(format!(
            "piece {piece} is built in, not downloaded — only {}..=255 can be removed",
            library::FIRST_DOWNLOADED
        )));
    }
    let found = library::scan(dir);
    let Some(stored) = found.pieces.iter().find(|s| s.id == piece) else {
        let on_robot: Vec<String> = found
            .pieces
            .iter()
            .map(|s| format!("{} ({})", s.id, s.name))
            .collect();
        return Err(invalid(if on_robot.is_empty() {
            format!("piece {piece} is not on this robot — no pieces have been downloaded")
        } else {
            format!(
                "piece {piece} is not on this robot — it has {}",
                on_robot.join(", ")
            )
        }));
    };
    std::fs::remove_file(&stored.path).map_err(|e| io(&stored.path, e))?;
    tracing::info!(piece, name = %stored.name, "chorale: piece removed");
    Ok(proto::ChoralePiece {
        piece,
        name: stored.name.clone(),
        path: stored.path.display().to_string(),
        parts: library::part_names(&stored.score),
        bpm: stored.score.bpm,
        duration_s: stored.score.duration_s(),
        ..Default::default()
    })
}

/// `org/name`, checked before any of it reaches a URL or a file name.
fn repo_parts(repo: &str) -> Result<(&str, &str), proto::Error> {
    let bad = || invalid(format!("{repo} is not an org/name dataset"));
    let (org, name) = repo.split_once('/').ok_or_else(bad)?;
    for part in [org, name] {
        if part.is_empty() || part.starts_with('.') || part.contains(['/', '\\']) {
            return Err(bad());
        }
    }
    Ok((org, name))
}

fn is_midi(file: &str) -> bool {
    let lower = file.to_ascii_lowercase();
    lower.ends_with(".mid") || lower.ends_with(".midi")
}

/// Everything at the top of a dataset revision, as the Hub lists it.
async fn tree(
    client: &reqwest::Client,
    repo: &str,
    revision: &str,
) -> Result<Vec<String>, proto::Error> {
    let url = format!("https://huggingface.co/api/datasets/{repo}/tree/{revision}");
    let bytes = http::get_bytes(client, &url, None)
        .await
        .map_err(|e| e.to_rpc_error())?;
    let listing: serde_json::Value = serde_json::from_slice(&bytes).map_err(|e| {
        proto::Error::new(
            proto::code::NETWORK,
            format!("listing {repo}@{revision}: {e}"),
        )
    })?;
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

/// The one MIDI file in a listing. Several is a refusal naming them, not a guess.
fn sole_midi(files: &[String], repo: &str) -> Result<String, proto::Error> {
    let mut candidates: Vec<&String> = files.iter().filter(|f| is_midi(f)).collect();
    candidates.sort();
    match candidates.as_slice() {
        [one] => Ok((*one).clone()),
        [] => Err(invalid(format!(
            "{repo} has no .mid at the top of the dataset"
        ))),
        many => Err(invalid(format!(
            "{repo} has {} scores — name one with `{repo}:<file>`: {}",
            many.len(),
            many.iter()
                .map(|c| c.as_str())
                .collect::<Vec<_>>()
                .join(", ")
        ))),
    }
}

fn invalid(message: String) -> proto::Error {
    proto::Error::new(proto::code::INVALID_PARAMS, message)
}

fn io(path: &Path, e: std::io::Error) -> proto::Error {
    proto::Error::new(
        proto::code::INTERNAL_ERROR,
        format!("{}: {e}", path.display()),
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    const STRUT: &[u8] = include_bytes!("../../sounds/scores/duck_strut.mid");

    fn temp(tag: &str) -> std::path::PathBuf {
        let dir =
            std::env::temp_dir().join(format!("updater-chorale-{tag}-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        dir
    }

    #[test]
    fn a_singable_score_is_stored_under_its_hashed_id() {
        let dir = temp("store");
        let piece = store(
            &dir,
            "ducks",
            "strut",
            STRUT,
            "ducks/strut",
            "main",
            "strut.mid",
        )
        .expect("stored");
        assert_eq!(piece.piece, library::piece_id(STRUT));
        assert!(piece.piece >= library::FIRST_DOWNLOADED);
        assert_eq!(piece.name, "ducks--strut");
        assert_eq!(piece.parts, ["bass", "tenor", "alto", "soprano"]);
        assert_eq!(piece.replaced, None);
        assert!(dir.join("ducks--strut.mid").is_file());
        assert!(!dir.join("ducks--strut.mid.part").exists());

        // Downloading the same dataset again is a replacement, not a collision.
        let again = store(
            &dir,
            "ducks",
            "strut",
            STRUT,
            "ducks/strut",
            "main",
            "strut.mid",
        )
        .expect("replaced");
        assert_eq!(
            again.replaced, None,
            "same bytes, same id: nothing replaced"
        );

        let mut edited = STRUT.to_vec();
        edited.push(0);
        // Trailing junk after the last chunk is ignored by the parser — and changes the hash, the
        // way a new revision of the dataset would.
        if library::piece_id(&edited) != piece.piece {
            let newer = store(
                &dir,
                "ducks",
                "strut",
                &edited,
                "ducks/strut",
                "v2",
                "strut.mid",
            )
            .expect("replaced");
            assert_eq!(newer.replaced, Some(piece.piece));
        }
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn a_file_that_will_not_sing_is_refused_and_not_stored() {
        let dir = temp("refuse");
        let error = store(
            &dir,
            "ducks",
            "junk",
            b"MThd nope",
            "ducks/junk",
            "main",
            "junk.mid",
        )
        .unwrap_err();
        assert_eq!(error.code, proto::code::INCOMPATIBLE);
        assert!(
            error.message.contains("not a piece a duck can sing"),
            "{}",
            error.message
        );
        assert!(!dir.join("ducks--junk.mid").exists());
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn the_same_id_from_another_dataset_is_refused() {
        let dir = temp("collide");
        let first = store(
            &dir,
            "ducks",
            "strut",
            STRUT,
            "ducks/strut",
            "main",
            "a.mid",
        )
        .unwrap();
        let error = store(
            &dir,
            "geese",
            "strut",
            STRUT,
            "geese/strut",
            "main",
            "a.mid",
        )
        .unwrap_err();
        assert!(error.message.contains("ducks--strut"), "{}", error.message);
        assert!(
            error
                .message
                .contains(&format!("robotctl chorale remove {}", first.piece)),
            "{}",
            error.message
        );
        assert!(!dir.join("geese--strut.mid").exists());
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn remove_takes_a_downloaded_piece_and_refuses_a_built_in_one() {
        let dir = temp("remove");
        let piece = store(
            &dir,
            "ducks",
            "strut",
            STRUT,
            "ducks/strut",
            "main",
            "a.mid",
        )
        .unwrap();
        assert!(remove(&dir, 2).unwrap_err().message.contains("built in"));
        let missing = remove(&dir, piece.piece ^ 1).unwrap_err();
        assert!(
            missing.message.contains("ducks--strut"),
            "{}",
            missing.message
        );
        let removed = remove(&dir, piece.piece).expect("removed");
        assert_eq!(removed.name, "ducks--strut");
        assert!(!dir.join("ducks--strut.mid").exists());
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn a_dataset_spec_is_checked_before_it_reaches_a_path() {
        assert!(repo_parts("ducks/strut").is_ok());
        for bad in [
            "strut",
            "/strut",
            "ducks/",
            "../x",
            "ducks/.hidden",
            "a/b/c",
        ] {
            assert!(repo_parts(bad).is_err(), "{bad}");
        }
    }

    #[test]
    fn one_midi_is_the_answer_and_several_is_a_question() {
        let one = vec!["README.md".to_owned(), "piece.mid".to_owned()];
        assert_eq!(sole_midi(&one, "d/p").unwrap(), "piece.mid");
        let none = vec!["README.md".to_owned()];
        assert!(
            sole_midi(&none, "d/p")
                .unwrap_err()
                .message
                .contains("no .mid")
        );
        let two = vec!["b.mid".to_owned(), "a.MIDI".to_owned()];
        let why = sole_midi(&two, "d/p").unwrap_err().message;
        assert!(why.contains("a.MIDI, b.mid"), "{why}");
    }
}
