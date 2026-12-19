//! Pieces that did not ship in the binary: MIDI files downloaded from a Hugging Face dataset onto
//! one robot (`robotctl chorale download`), and the rules every duck uses to agree on them.
//!
//! `updaterd` does the downloading — it is the process with a network stack and the Hub token —
//! and `robotd` does the singing. Both link this module, so the two halves cannot disagree about
//! what a stored piece's id is, or about what counts as a piece a duck can sing.
//!
//! ## The id is the file
//!
//! The chorale beacon names its piece in one byte (`ChoraleBeacon::piece`), and there is no room
//! to widen it: with a full roster the beacon is 29 of the 31 bytes a legacy advertisement may
//! carry. So the byte is split. Ids below [`FIRST_DOWNLOADED`] are the pieces compiled in;
//! [`FIRST_DOWNLOADED`] and up are downloaded ones, and their id is a hash of the file's bytes
//! ([`piece_id`]).
//!
//! That is what lets two ducks agree with no coordination at all: the same file is the same id on
//! every robot that downloaded it, and a duck holding a different file (an older revision of the
//! dataset, say) has a different id and does not join — which is right, because it would sing
//! different notes. Two *different* files can land on the same id; with 128 slots and a handful of
//! pieces that is rare, and it is caught on the robot at download time ([`collision`]) rather
//! than discovered mid-performance.

use std::path::{Path, PathBuf};

use sha2::{Digest, Sha256};

use super::{Part, Score, midi};

/// Where `updaterd` stores downloaded pieces and `robotd` reads them, on a board. Outside every
/// release directory, so a piece somebody chose survives an update and a rollback.
pub const DEFAULT_DIR: &str = "/var/lib/robot/chorale";

/// The lowest beacon id a downloaded piece can have. Everything below is a built-in piece (and 0
/// is the idle beacon).
pub const FIRST_DOWNLOADED: u8 = 128;

/// The extension a stored piece has. Anything else in the directory is ignored.
pub const EXTENSION: &str = "mid";

/// The largest file accepted. A four-part MuseScore export of a long piece is tens of kilobytes;
/// this is a sanity bound, not a tuning knob.
pub const MAX_BYTES: usize = 512 * 1024;

/// The longest piece accepted, seconds. The beat counter on the air is a byte, unwrapped by the
/// follower, so length is not a correctness limit — this is so a file with a stray note an hour
/// in is refused rather than holding a room of ducks for an hour.
pub const MAX_DURATION_S: f64 = 600.0;

/// The range each part sings well in, as MIDI numbers, indexed by [`Part`] — bass A2..A3, tenor
/// E3..E4, alto A3..A4, soprano D4..D5. What the shipped quartets are written inside. A downloaded
/// score outside it is *warned about*, not refused ([`out_of_range`]): these are what sounds good
/// on a duck's speaker, not what the synth can produce, and an arrangement may step outside on
/// purpose — a bass a third lower for weight, a squeal an octave above the soprano.
pub const PART_RANGES: [(u8, u8); 4] = [(45, 57), (52, 64), (57, 69), (62, 74)];

/// The beacon id of a downloaded piece: [`FIRST_DOWNLOADED`] plus the low seven bits of the first
/// byte of the file's SHA-256.
///
/// Of the bytes, not of the parsed score, and not of the name: two ducks agree on this only if
/// they would sing the same thing, and the bytes are what they both have.
pub fn piece_id(bytes: &[u8]) -> u8 {
    FIRST_DOWNLOADED | (Sha256::digest(bytes)[0] & 0x7f)
}

/// The other sixteen bits of a downloaded piece's identity: the second and third bytes of the
/// file's SHA-256, big-endian. The beacon carries them beside [`piece_id`]
/// (`ChoraleBeacon::piece_check`), so ducks holding two *different* files that share an id — one
/// pair in 128 — do not join each other's performance and sing two songs at once.
pub fn piece_check(bytes: &[u8]) -> u16 {
    let digest = Sha256::digest(bytes);
    u16::from_be_bytes([digest[1], digest[2]])
}

/// Whether `id` is in the downloaded range.
pub fn is_downloaded(id: u8) -> bool {
    id >= FIRST_DOWNLOADED
}

/// Why a score is not one a duck can sing, or `None` when it is.
///
/// One part or more, and no longer than [`MAX_DURATION_S`]. Range is not a reason: see
/// [`out_of_range`].
pub fn unsingable(score: &Score) -> Option<String> {
    if score.parts().is_empty() {
        return Some("it has no parts".to_owned());
    }
    let duration = score.duration_s();
    if duration > MAX_DURATION_S {
        return Some(format!(
            "it runs {duration:.0} s, longer than the {MAX_DURATION_S:.0} s a chorale piece may"
        ));
    }
    None
}

/// Each part that leaves its range ([`PART_RANGES`]), as one line naming its lowest and highest
/// note and the range — empty when every note is inside. A warning to print, not a refusal.
pub fn out_of_range(score: &Score) -> Vec<String> {
    let mut lines = Vec::new();
    for part in Part::ALL {
        let (low, high) = PART_RANGES[part as usize];
        let outside: Vec<u8> = score
            .line(part)
            .map(|n| n.midi)
            .filter(|m| !(low..=high).contains(m))
            .collect();
        let (Some(lowest), Some(highest)) = (outside.iter().min(), outside.iter().max()) else {
            continue;
        };
        let reach = if lowest == highest {
            note_name(*lowest)
        } else {
            format!("{}..{}", note_name(*lowest), note_name(*highest))
        };
        lines.push(format!(
            "the {} sings {reach}, outside its range {}..{} ({} notes)",
            part.as_str(),
            note_name(low),
            note_name(high),
            outside.len(),
        ));
    }
    lines
}

/// Read a downloaded file into a score a duck can sing, or say why it is not one.
///
/// What `updaterd` runs before storing a file and `robotd` runs when it loads one, so a file that
/// got onto the disk some other way is held to the same rules.
pub fn check(bytes: &[u8], name: &str) -> Result<Score, String> {
    if bytes.len() > MAX_BYTES {
        return Err(format!(
            "{} bytes is too large for a score (at most {MAX_BYTES})",
            bytes.len()
        ));
    }
    let mut score = midi::parse(bytes).map_err(|e| e.to_string())?.score;
    if let Some(why) = unsingable(&score) {
        return Err(why);
    }
    score.name = name.to_owned();
    Ok(score)
}

/// One piece in the directory.
#[derive(Debug, Clone)]
pub struct Stored {
    pub id: u8,
    /// [`piece_check`] of the file — what a beacon for this piece must also carry.
    pub check: u16,
    /// The file name without its extension — `<org>--<name>` for a download.
    pub name: String,
    pub path: PathBuf,
    pub score: Score,
}

/// The file name a dataset's piece is stored under: `<org>--<name>.mid`. One file per dataset, so
/// downloading it again replaces it.
pub fn file_name(org: &str, name: &str) -> String {
    format!("{org}--{name}.{EXTENSION}")
}

/// What [`scan`] found.
#[derive(Debug, Clone, Default)]
pub struct Scan {
    /// Every piece that reads and is singable, ordered by id then name.
    pub pieces: Vec<Stored>,
    /// Files that did not, and why — for the caller to log. One bad file does not take the
    /// others with it.
    pub skipped: Vec<(PathBuf, String)>,
}

/// Read the library in `dir`. A missing directory is an empty library.
pub fn scan(dir: &Path) -> Scan {
    let mut found = Scan::default();
    let Ok(entries) = std::fs::read_dir(dir) else {
        return found;
    };
    let mut paths: Vec<PathBuf> = entries
        .filter_map(Result::ok)
        .map(|e| e.path())
        .filter(|p| p.extension().is_some_and(|x| x == EXTENSION))
        .collect();
    paths.sort();
    for path in paths {
        let Some(name) = path.file_stem().and_then(|s| s.to_str()).map(str::to_owned) else {
            continue;
        };
        let read = std::fs::read(&path)
            .map_err(|e| e.to_string())
            .and_then(|bytes| {
                check(&bytes, &name).map(|score| (piece_id(&bytes), piece_check(&bytes), score))
            });
        match read {
            Ok((id, check, score)) => found.pieces.push(Stored {
                id,
                check,
                name,
                path,
                score,
            }),
            Err(why) => found.skipped.push((path, why)),
        }
    }
    found
        .pieces
        .sort_by(|a, b| a.id.cmp(&b.id).then(a.name.cmp(&b.name)));
    found
}

/// A stored piece other than `replacing` that already has `id` — the collision a download must
/// refuse, because the beacon could not tell the two apart.
pub fn collision<'a>(stored: &'a [Stored], id: u8, replacing: &str) -> Option<&'a Stored> {
    stored.iter().find(|s| s.id == id && s.name != replacing)
}

/// The note name of a MIDI number, `C4` being 60.
fn note_name(midi: u8) -> String {
    const NAMES: [&str; 12] = [
        "C", "C#", "D", "D#", "E", "F", "F#", "G", "G#", "A", "A#", "B",
    ];
    format!("{}{}", NAMES[midi as usize % 12], i32::from(midi) / 12 - 1)
}

/// Parts actually sung, by name — for a download's summary.
pub fn part_names(score: &Score) -> Vec<String> {
    score
        .parts()
        .iter()
        .map(Part::as_str)
        .map(str::to_owned)
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn duck_strut_bytes() -> &'static [u8] {
        include_bytes!("../../scores/duck_strut.mid")
    }

    #[test]
    fn a_downloaded_id_is_stable_and_never_a_built_in() {
        let bytes = duck_strut_bytes();
        let id = piece_id(bytes);
        assert!(is_downloaded(id), "{id}");
        assert_eq!(id, piece_id(bytes), "same bytes, same id");
        // Every first hash byte lands in range — and none of them on the idle beacon.
        for first in 0..=255u8 {
            let id = FIRST_DOWNLOADED | (first & 0x7f);
            assert!(id >= FIRST_DOWNLOADED);
        }
    }

    #[test]
    fn the_check_is_the_next_sixteen_bits_of_the_same_hash() {
        let bytes = duck_strut_bytes();
        let digest = Sha256::digest(bytes);
        assert_eq!(piece_id(bytes), FIRST_DOWNLOADED | (digest[0] & 0x7f));
        assert_eq!(
            piece_check(bytes),
            u16::from_be_bytes([digest[1], digest[2]])
        );
        // Bytes that share the id still differ in the check, almost always: one file in 128 shares
        // an id with this one, one in eight million shares both.
        let mut altered = bytes.to_vec();
        let mut same_id = None;
        for k in 0u32..20_000 {
            altered.truncate(bytes.len());
            altered.extend(k.to_be_bytes());
            if piece_id(&altered) == piece_id(bytes) {
                same_id = Some(altered.clone());
                break;
            }
        }
        let same_id = same_id.expect("one in 128 shares the id");
        assert_ne!(piece_check(&same_id), piece_check(bytes));
    }

    #[test]
    fn a_different_file_is_almost_always_a_different_id() {
        // Not a guarantee — that is what `collision` is for — but over a spread of edits the ids
        // must actually spread, or the hash is not doing its job.
        let bytes = duck_strut_bytes();
        let ids: std::collections::BTreeSet<u8> = (0..64u8)
            .map(|n| {
                let mut edited = bytes.to_vec();
                edited.push(n);
                piece_id(&edited)
            })
            .collect();
        assert!(ids.len() > 32, "{} distinct ids from 64 files", ids.len());
    }

    #[test]
    fn the_shipped_quartet_passes_the_download_check() {
        let score = check(duck_strut_bytes(), "duck-strut").expect("singable");
        assert_eq!(score.name, "duck-strut");
        assert!(out_of_range(&score).is_empty());
        assert_eq!(part_names(&score), ["bass", "tenor", "alto", "soprano"]);
    }

    #[test]
    fn a_file_that_is_not_midi_is_refused_saying_so() {
        let why = check(b"<html>404</html>", "x").unwrap_err();
        assert!(why.contains("not a MIDI file"), "{why}");
    }

    #[test]
    fn a_note_out_of_range_is_warned_about_not_refused() {
        let mut score = Score::duck_strut();
        let note = score
            .notes
            .iter_mut()
            .find(|n| n.part == Part::Soprano)
            .expect("a soprano");
        note.midi = 84;
        assert_eq!(unsingable(&score), None, "range is not a refusal");
        let warned = out_of_range(&score);
        assert_eq!(warned.len(), 1, "{warned:?}");
        assert!(
            warned[0].contains("soprano sings C6, outside its range D4..D5 (1 notes)"),
            "{warned:?}"
        );
    }

    #[test]
    fn an_overlong_piece_is_refused() {
        let mut score = Score::duck_strut();
        let last = score.notes.last_mut().expect("notes");
        last.start_beat = 10_000.0;
        let why = unsingable(&score).expect("refused");
        assert!(why.contains("longer than"), "{why}");
    }

    #[test]
    fn an_oversized_file_is_refused_before_parsing() {
        let why = check(&vec![0u8; MAX_BYTES + 1], "x").unwrap_err();
        assert!(why.contains("too large"), "{why}");
    }

    #[test]
    fn the_library_reads_what_is_there_and_skips_what_does_not_sing() {
        let dir = std::env::temp_dir().join(format!("chorale-library-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        std::fs::write(dir.join(file_name("ducks", "strut")), duck_strut_bytes()).unwrap();
        std::fs::write(dir.join(file_name("ducks", "broken")), b"nope").unwrap();
        std::fs::write(dir.join("notes.txt"), b"ignored").unwrap();

        let found = scan(&dir);
        assert_eq!(found.skipped.len(), 1, "{:?}", found.skipped);
        let stored = found.pieces;
        assert_eq!(stored.len(), 1, "{stored:?}");
        assert_eq!(stored[0].name, "ducks--strut");
        assert_eq!(stored[0].id, piece_id(duck_strut_bytes()));

        // The same bytes under another dataset's name collide; re-downloading the same dataset
        // does not.
        assert!(collision(&stored, stored[0].id, "other--piece").is_some());
        assert!(collision(&stored, stored[0].id, "ducks--strut").is_none());

        std::fs::remove_dir_all(&dir).unwrap();
        assert!(
            scan(&dir).pieces.is_empty(),
            "a missing directory is an empty library"
        );
    }
}
