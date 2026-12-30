//! Who this duck is: a few numbers of its own that shift what the brain chooses, so two ducks side
//! by side do not behave the same.
//!
//! Each trait is 0 to 1, and 0.5 is the duck as `brain.rs` is written. They come from the same seed
//! as the duck's voice (`sounds::hardware_seed`, the SoC serial hashed), so a duck keeps its
//! character across reflashes and updates, and `[personality]` sets any of them by hand.
//! `docs/design/autonomous.md` says what each one changes.

use robotd_params::PersonalityParams;

/// The traits, each 0 to 1.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Personality {
    /// Needs people: gets lonely sooner, goes over to them more, calls out more, stays longer.
    pub sociable: f64,
    /// Plays: the ball, zoomies, dancing, fetching, running off with what it was given.
    pub playful: f64,
    /// Looks into things: smells and inspects objects, visits other ducks, explores.
    pub curious: f64,
    /// Tires slowly and walks briskly; a low one naps more.
    pub energetic: f64,
    /// Quacks and shows how it feels.
    pub expressive: f64,
    /// Which feelings it shows: 1 laughs and says yes, 0 mocks and gets cross.
    pub sweet: f64,
    /// Not easily tricked: how good it gets at the circle game in the end (`circle.rs`).
    pub cunning: f64,
    /// The colour it loves, and the one it cannot stand.
    pub loves: Colour,
    pub hates: Colour,
    /// The shape of thing it likes; the other one it likes less. `None` minds no shape.
    pub likes: Option<Form>,
}

/// A colour, as the camera names an object's (`uyvy::shape::colour_name`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Colour {
    Red,
    Orange,
    Brown,
    Yellow,
    Green,
    Blue,
    Purple,
    Pink,
    White,
    Grey,
    Black,
}

/// The colours a duck may love or hate: the bright ones, which an object is worth noticing for.
const TASTES: [Colour; 7] = [
    Colour::Red,
    Colour::Orange,
    Colour::Yellow,
    Colour::Green,
    Colour::Blue,
    Colour::Purple,
    Colour::Pink,
];

impl Colour {
    pub fn of(name: &str) -> Option<Self> {
        Some(match name {
            "red" => Self::Red,
            "orange" => Self::Orange,
            "brown" => Self::Brown,
            "yellow" => Self::Yellow,
            "green" => Self::Green,
            "blue" => Self::Blue,
            "purple" => Self::Purple,
            "pink" => Self::Pink,
            "white" => Self::White,
            "grey" => Self::Grey,
            "black" => Self::Black,
            _ => return None,
        })
    }

    pub fn name(self) -> &'static str {
        match self {
            Self::Red => "red",
            Self::Orange => "orange",
            Self::Brown => "brown",
            Self::Yellow => "yellow",
            Self::Green => "green",
            Self::Blue => "blue",
            Self::Purple => "purple",
            Self::Pink => "pink",
            Self::White => "white",
            Self::Grey => "grey",
            Self::Black => "black",
        }
    }
}

/// The shape of a thing, as far as liking it goes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Form {
    /// A pen, a stick: at least twice as long as wide.
    Long,
    /// A ball, a cube, a cap: not much longer than wide.
    Round,
}

impl Form {
    /// From how long a thing is for its width; in between is neither.
    pub fn of(elongation: f64) -> Option<Self> {
        if elongation >= 2.0 {
            Some(Self::Long)
        } else if elongation <= 1.4 {
            Some(Self::Round)
        } else {
            None
        }
    }

    pub fn name(self) -> &'static str {
        match self {
            Self::Long => "long",
            Self::Round => "round",
        }
    }
}

impl Default for Personality {
    /// The duck as the brain is written.
    fn default() -> Self {
        Self {
            sociable: 0.5,
            playful: 0.5,
            curious: 0.5,
            energetic: 0.5,
            expressive: 0.5,
            sweet: 0.5,
            cunning: 0.5,
            loves: Colour::Yellow,
            hates: Colour::Purple,
            likes: None,
        }
    }
}

/// Traits are drawn in this range: every duck has a bit of everything.
const LOW: f64 = 0.1;
const HIGH: f64 = 0.9;

impl Personality {
    /// The traits a seed gives. Not the voice's numbers: its own stream from the same seed.
    pub fn from_seed(seed: u32) -> Self {
        let mut state = u64::from(seed) ^ 0x7065_7273_6f6e_6121;
        let mut draw = || {
            // splitmix64: a fixed derivation, so a duck keeps its traits across versions.
            state = state.wrapping_add(0x9E37_79B9_7F4A_7C15);
            let mut z = state;
            z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
            z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
            z ^= z >> 31;
            LOW + (HIGH - LOW) * (z >> 11) as f64 / (1u64 << 53) as f64
        };
        let (sociable, playful, curious, energetic, expressive, sweet) =
            (draw(), draw(), draw(), draw(), draw(), draw());
        // Tastes after the traits, so the traits stay what they were. `draw` is 0.1 to 0.9.
        let mut pick = |n: usize| (((draw() - LOW) / (HIGH - LOW)) * n as f64) as usize % n;
        let loves = TASTES[pick(TASTES.len())];
        let hates = TASTES
            .iter()
            .copied()
            .filter(|c| *c != loves)
            .nth(pick(TASTES.len() - 1))
            .unwrap_or(Colour::Brown);
        let likes = [None, Some(Form::Long), Some(Form::Round)][pick(3)];
        // Newer than the rest, so drawn last: the others stay what they were.
        let cunning = draw();
        Self {
            sociable,
            playful,
            curious,
            energetic,
            expressive,
            sweet,
            cunning,
            loves,
            hates,
            likes,
        }
    }

    /// This duck's: from its seed, with what the config sets by hand on top. No seed to read (a
    /// laptop without `DUCK_IDENTITY`) is the duck as written.
    pub fn of_this_duck(set: &PersonalityParams) -> Self {
        let drawn = match sounds::hardware_seed() {
            Ok(seed) => Self::from_seed(seed),
            Err(why) => {
                tracing::warn!(%why, "no seed for a personality — an ordinary duck");
                Self::default()
            }
        };
        drawn.with(set)
    }

    /// With what the config sets.
    pub fn with(self, set: &PersonalityParams) -> Self {
        let pick = |set: Option<f64>, drawn: f64| set.map_or(drawn, |v| v.clamp(0.0, 1.0));
        Self {
            sociable: pick(set.sociable, self.sociable),
            playful: pick(set.playful, self.playful),
            curious: pick(set.curious, self.curious),
            energetic: pick(set.energetic, self.energetic),
            expressive: pick(set.expressive, self.expressive),
            sweet: pick(set.sweet, self.sweet),
            cunning: pick(set.cunning, self.cunning),
            loves: set
                .loves
                .as_deref()
                .and_then(Colour::of)
                .unwrap_or(self.loves),
            hates: set
                .hates
                .as_deref()
                .and_then(Colour::of)
                .unwrap_or(self.hates),
            likes: match set.likes.as_deref() {
                Some("long") => Some(Form::Long),
                Some("round") => Some(Form::Round),
                Some(_) => None,
                None => self.likes,
            },
        }
    }
}

/// A factor from a trait: 1 at 0.5, `most` at 1 and its inverse at 0.
pub fn factor(trait_: f64, most: f64) -> f64 {
    most.powf(2.0 * trait_ - 1.0)
}

impl std::fmt::Display for Personality {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(
            f,
            "sociable {:.2}, playful {:.2}, curious {:.2}, energetic {:.2}, expressive {:.2}, sweet {:.2}, cunning {:.2}; \
             loves {}, hates {}, likes {} things",
            self.sociable,
            self.playful,
            self.curious,
            self.energetic,
            self.expressive,
            self.sweet,
            self.cunning,
            self.loves.name(),
            self.hates.name(),
            self.likes.map_or("all", Form::name)
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Pinned: a duck must not change character with an update.
    #[test]
    fn a_seed_always_gives_the_same_duck() {
        let a = Personality::from_seed(0xC96F_1146);
        assert_eq!(a, Personality::from_seed(0xC96F_1146));
        assert_eq!(format!("{a}"), PINNED);
    }
    const PINNED: &str = "sociable 0.25, playful 0.21, curious 0.17, energetic 0.17, expressive 0.74, sweet 0.63, cunning 0.88; \
         loves pink, hates purple, likes round things";

    #[test]
    fn ducks_differ_and_stay_in_range() {
        let ducks: Vec<_> = (0..200).map(Personality::from_seed).collect();
        let traits = |p: &Personality| {
            [
                p.sociable,
                p.playful,
                p.curious,
                p.energetic,
                p.expressive,
                p.sweet,
                p.cunning,
            ]
        };
        for d in &ducks {
            assert!(traits(d).iter().all(|t| (LOW..=HIGH).contains(t)), "{d}");
        }
        for i in 0..7 {
            let mean = ducks.iter().map(|d| traits(d)[i]).sum::<f64>() / 200.0;
            assert!((mean - 0.5).abs() < 0.06, "trait {i} averages {mean}");
            let spread = ducks
                .iter()
                .filter(|d| (traits(d)[i] - 0.5).abs() > 0.25)
                .count();
            assert!(
                spread > 40,
                "trait {i}: only {spread} ducks far from the middle"
            );
        }
    }

    #[test]
    fn the_config_sets_a_trait_and_leaves_the_rest() {
        let set = PersonalityParams {
            playful: Some(1.0),
            sweet: Some(7.0),
            ..PersonalityParams::default()
        };
        let drawn = Personality::from_seed(3);
        let p = drawn.with(&set);
        assert_eq!((p.playful, p.sweet), (1.0, 1.0));
        assert_eq!(p.curious, drawn.curious);
    }

    #[test]
    fn a_middle_trait_changes_nothing() {
        assert_eq!(factor(0.5, 2.0), 1.0);
        assert!((factor(1.0, 2.0) - 2.0).abs() < 1e-12);
        assert!((factor(0.0, 2.0) - 0.5).abs() < 1e-12);
    }
}
