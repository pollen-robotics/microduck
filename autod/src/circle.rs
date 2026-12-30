//! What the duck has learned of the circle game: gullible at first, and wiser with every day it is
//! played with, as far as its character goes (`Personality::cunning`): about a coin toss in the end,
//! never much better, or the joke would be over.
//!
//! Pure: the brain asks [`Circle::play`] with the wall clock, and `main.rs` keeps it in a file.

use serde::{Deserialize, Serialize};

/// Games that teach it something in one day; more in the same day are only for fun.
pub const LESSONS_A_DAY: u32 = 3;
/// It falls for it every time for this many lessons: the first day.
pub const GULLIBLE: u32 = 3;
/// And has nothing left to learn after this many: ten days of play, or weeks of less.
pub const TRAINED: u32 = 30;
/// How often a trained duck sees it coming, from the least cunning to the most: the ducks drawn,
/// 0.1 to 0.9, get 0.26 to 0.74.
const LEAST: f64 = 0.2;
const MOST: f64 = 0.8;

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Circle {
    /// Games that taught it something.
    pub lessons: u32,
    /// The day of the last game, in days since the epoch, and the lessons it gave.
    pub day: u64,
    pub today: u32,
}

impl Circle {
    /// As kept in the file, or only the number of lessons, which is what a person writes there.
    pub fn read(text: &str) -> Option<Self> {
        let lessons = |lessons| Self {
            lessons,
            ..Self::default()
        };
        let text = text.trim();
        let number = text.parse().ok().map(lessons);
        number.or_else(|| serde_json::from_str(text).ok())
    }

    /// The chance a duck this cunning (0 to 1) sees the next one coming.
    pub fn chance(&self, cunning: f64) -> f64 {
        let learned = f64::from(self.lessons.saturating_sub(GULLIBLE));
        let end = LEAST + (MOST - LEAST) * cunning;
        end * (learned / f64::from(TRAINED - GULLIBLE)).min(1.0)
    }

    /// A game played at `unix`, won or lost: what it learns from it.
    pub fn play(&mut self, unix: u64) {
        let day = unix / 86_400;
        // Any other day is a new one: a robot's clock may start out wrong and jump.
        if day != self.day {
            self.day = day;
            self.today = 0;
        }
        if self.today < LESSONS_A_DAY && self.lessons < TRAINED {
            self.today += 1;
            self.lessons += 1;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Gullible all of the first day however often it is played, then a little wiser each day,
    /// and as good as its character lets it for good in the end.
    #[test]
    fn it_learns_over_days_and_stops_where_its_character_does() {
        let mut c = Circle::default();
        let mut last = 0.0;
        for day in 0..60u64 {
            for game in 0..20 {
                if day == 0 {
                    assert_eq!(c.chance(1.0), 0.0, "game {game}");
                }
                c.play((20_000 + day) * 86_400 + game * 60);
            }
            assert!(
                c.chance(0.5) >= last && c.chance(0.5) - last < 0.06,
                "day {day}"
            );
            last = c.chance(0.5);
            if day == 5 {
                assert!((0.2..0.35).contains(&last), "{last}");
            }
            assert_eq!((last - 0.5).abs() < 1e-9, day >= 9, "day {day}: {last}");
        }
        assert!((c.chance(0.1) - 0.26).abs() < 1e-9 && (c.chance(0.9) - 0.74).abs() < 1e-9);
    }

    /// Kept between runs; a file from another version, or with only the lessons in it, still reads.
    #[test]
    fn what_it_learned_is_kept() {
        let mut c = Circle::default();
        c.play(20_000 * 86_400);
        let text = serde_json::to_string(&c).unwrap();
        assert_eq!(Circle::read(&text), Some(c));
        for text in ["30\n", r#"{"lessons": 30}"#] {
            assert_eq!(Circle::read(text).unwrap().lessons, TRAINED);
        }
        assert_eq!(Circle::read("{lessons: 30}"), None);
    }
}
