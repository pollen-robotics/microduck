//! What the advertisement carries besides the name: the robot's IPv4 address.
//!
//! Platform-independent, and here rather than in [`crate::bluez`] for [`crate::gatt`]'s reason —
//! it is wire contract. The robot encodes with [`address_data`] and `duckctl` decodes with
//! [`address_in`], so the two halves cannot disagree about the layout. A decoder written
//! separately in the client would agree only with itself.
//!
//! ## Why the advertisement rather than a call
//!
//! `net.status` already reports the address, and reading it costs a connection, a bond and the
//! PIN — per robot. `duckctl scan` deliberately connects to nothing, which is what makes it the
//! command to reach for when a robot is unreachable, so a listing can only report what an
//! advertisement carries. Broadcasting the address is therefore the only way `scan` can answer
//! "where do I ssh?", and that is the question a listing is most often read to answer.
//!
//! ## Why four bytes and no more
//!
//! A legacy advertisement holds **31 bytes**, and `btd` already spends 21: flags (3) and a
//! 128-bit service UUID (2 + 16). One manufacturer-data field costs 2 for its header and 2 for the
//! company id, so the payload has 6 bytes to live in and this one uses 4. The name is not in that
//! budget — BlueZ puts a Local Name in the scan response, which has 31 bytes of its own.
//!
//! That is the whole reason the SSID is not here too: an SSID is up to 32 bytes on its own, so no
//! version of it fits. It stays a `wifi status` question.
//!
//! ## Why the address is always present
//!
//! A robot with no wifi advertises [`Ipv4Addr::UNSPECIFIED`] rather than dropping the field. The
//! field is then evidence in itself: absent means a robot on a release that predates this, present
//! and zero means a robot that has no address, and those two want different next moves. Dropping
//! the field would collapse them into one blank column.
//!
//! ## The extended twin carries one byte more
//!
//! `btd` puts the same payload on the air twice: once as a legacy advertisement and once as an
//! extended one, because the robot's controller cannot take a connection from a central that offers
//! channel selection algorithm #2 over a legacy advertisement (`app-path-design.md` §3.8). The two
//! arrive from different random addresses, so to a scanner they are two peripherals with the same
//! name — which `duckctl` refuses as a collision unless it can tell they are one robot.
//!
//! [`EXTENDED_MARK`] after the address is how it tells. The extended advertisement has no 31-byte
//! budget, so the byte costs nothing there, and the legacy payload is unchanged.
//!
//! **macOS often reports the two as one device**, and then joins their fields end to end rather
//! than keeping either: once the twin has been heard the manufacturer data reads
//! `c0a80a94 c0a80a9401`, four bytes and five, and the service UUID is listed twice. Measured with
//! a bonded robot (2026-12-03). So [`address_in`] also reads two fields joined in either order,
//! provided they carry the same address, and [`is_extended`] is true of the join — that device is
//! the twin as much as the legacy one.
//!
//! ## The extended twin also carries the robot's first name
//!
//! A robot advertises the name it was given, and its label carries the one it was born with
//! (`duck-7bf7`) — the id in its setup code. Once it is renamed the two differ, and a client
//! holding the label could not tell which robot in range it belongs to. So the twin carries the
//! first name too, as service data under [`crate::gatt::SERVICE_UUID`]: [`first_name_data`] and
//! [`first_name_in`].
//!
//! **Only the twin**, because the legacy advertisement has 2 bytes left and a new field costs at
//! least 3, and the address field cannot grow without every client already installed losing the
//! address — installed clients read four bytes or five, nothing else. A separate field in the twin is
//! one those clients never look at. What that costs: a busy robot broadcasts no twin, and a central
//! that does not scan extended advertising never sees the first name. Both still have the
//! advertised name.

use std::collections::HashMap;
use std::net::Ipv4Addr;

/// The company id the payload is filed under.
///
/// `0xFFFF` is the id the Bluetooth SIG reserves for internal and interoperability testing, and it
/// is the correct choice for a project that has not been assigned one. Anyone else may use it too,
/// so **this is not an identity check**: [`address_in`] is only ever asked about a device that
/// already advertised [`crate::gatt::SERVICE_UUID`], which is the discriminator.
pub const COMPANY_ID: u16 = 0xFFFF;

/// The byte after the address that says "this is the extended twin of a legacy advertisement".
pub const EXTENDED_MARK: u8 = 0x01;
/// A non-connectable broadcast from a robot already serving another central.
pub const BUSY_MARK: u8 = 0x02;

/// Address payload for the non-connectable busy advertisement.
pub fn busy_address_data(address: Option<Ipv4Addr>) -> Vec<u8> {
    let mut data = address_data(address);
    data.push(BUSY_MARK);
    data
}

/// True only for the explicitly marked non-connectable broadcast.
pub fn is_busy(manufacturer_data: &HashMap<u16, Vec<u8>>) -> bool {
    field(manufacturer_data).is_some_and(|field| field.marks.contains(&BUSY_MARK))
}

/// The robot's address as it goes into the advertisement.
///
/// `None` — no wifi, or `configd` would not say — becomes [`Ipv4Addr::UNSPECIFIED`] rather than an
/// absent field, for the reason in this module's docs.
pub fn address_data(address: Option<Ipv4Addr>) -> Vec<u8> {
    address.unwrap_or(Ipv4Addr::UNSPECIFIED).octets().to_vec()
}

/// [`address_data`] followed by [`EXTENDED_MARK`], for the extended advertisement.
pub fn extended_address_data(address: Option<Ipv4Addr>) -> Vec<u8> {
    let mut data = address_data(address);
    data.push(EXTENDED_MARK);
    data
}

/// An address field as a scan reported it: the four address bytes, and the mark of each
/// advertisement it came from that carried one.
struct Field {
    address: [u8; 4],
    marks: Vec<u8>,
}

/// One advertisement's field: four bytes, or four and a mark.
fn piece(data: &[u8]) -> Option<([u8; 4], Option<u8>)> {
    match *data {
        [a, b, c, d] => Some(([a, b, c, d], None)),
        [a, b, c, d, mark @ (EXTENDED_MARK | BUSY_MARK)] => Some(([a, b, c, d], Some(mark))),
        _ => None,
    }
}

/// The field in either layout, or two of them joined end to end — see this module's docs on what
/// macOS does with the twin. `None` for anything else, and for a join whose halves disagree about
/// the address: there is no telling which of the two is current.
fn field(manufacturer_data: &HashMap<u16, Vec<u8>>) -> Option<Field> {
    let data = manufacturer_data.get(&COMPANY_ID)?.as_slice();
    let one = |(address, mark): ([u8; 4], Option<u8>)| Field {
        address,
        marks: mark.into_iter().collect(),
    };
    if let Some(piece) = piece(data) {
        return Some(one(piece));
    }
    // Two advertisements, each four or five bytes, in whichever order they arrived.
    (4..=5)
        .filter(|split| data.len() > *split)
        .find_map(|split| {
            let (first, first_mark) = piece(&data[..split])?;
            let (second, second_mark) = piece(&data[split..])?;
            (first == second).then(|| Field {
                address: first,
                marks: first_mark.into_iter().chain(second_mark).collect(),
            })
        })
}

/// The four address bytes, or `None` for anything [`field`] does not read.
fn address_bytes(manufacturer_data: &HashMap<u16, Vec<u8>>) -> Option<[u8; 4]> {
    field(manufacturer_data).map(|field| field.address)
}

/// Whether this is the extended twin — see this module's docs. On macOS that is the one device
/// both advertisements were merged into, once the twin has been heard.
pub fn is_extended(manufacturer_data: &HashMap<u16, Vec<u8>>) -> bool {
    field(manufacturer_data).is_some_and(|field| field.marks.contains(&EXTENDED_MARK))
}

/// The address a scan reported, if it reported one.
///
/// `None` covers three cases that a listing renders differently and this function does not
/// distinguish, because it cannot: no field at all, a field of the wrong length, and a field
/// saying `0.0.0.0`. The caller has the advertisement and can tell the first from the third; see
/// `duckctl`'s listing, which does.
pub fn address_in(manufacturer_data: &HashMap<u16, Vec<u8>>) -> Option<Ipv4Addr> {
    Some(Ipv4Addr::from(address_bytes(manufacturer_data)?))
        .filter(|address| !address.is_unspecified())
}

/// Whether this device broadcast an address field at all, however it reads.
///
/// Separate from [`address_in`] because "an older release, which broadcasts nothing" and "a robot
/// that is not on wifi" are the two things a blank address could mean, and a listing that cannot
/// tell them apart sends the reader to check the wrong thing.
pub fn has_address_field(manufacturer_data: &HashMap<u16, Vec<u8>>) -> bool {
    address_bytes(manufacturer_data).is_some()
}

/// The robot's first name as it goes into the twin's service data — see this module's docs.
pub fn first_name_data(first_name: &str) -> HashMap<uuid::Uuid, Vec<u8>> {
    HashMap::from([(crate::gatt::SERVICE_UUID, first_name.as_bytes().to_vec())])
}

/// The first name a scan reported, if the advertisement carried one.
///
/// Held to the bounds `btd` puts on the id it binds — ASCII, no whitespace, 1 to 128 bytes — so a
/// name this returns is one a setup code could carry.
pub fn first_name_in(service_data: &HashMap<uuid::Uuid, Vec<u8>>) -> Option<String> {
    let name = std::str::from_utf8(service_data.get(&crate::gatt::SERVICE_UUID)?).ok()?;
    let valid = (1..=128).contains(&name.len())
        && name.is_ascii()
        && !name.contains(|c: char| c.is_whitespace() || c.is_control());
    valid.then(|| name.to_owned())
}

#[cfg(test)]
mod tests {
    #[test]
    fn a_first_name_survives_the_twin() {
        use super::*;
        assert_eq!(
            first_name_in(&first_name_data("duck-7bf7")).as_deref(),
            Some("duck-7bf7")
        );
        assert_eq!(first_name_in(&HashMap::new()), None);
        for bad in ["", "duck 7bf7", "dück", "duck\n"] {
            assert_eq!(first_name_in(&first_name_data(bad)), None, "{bad:?}");
        }
        let other = HashMap::from([(crate::gatt::RPC_UUID, b"duck-7bf7".to_vec())]);
        assert_eq!(first_name_in(&other), None, "another service's data");
    }

    #[test]
    fn a_busy_broadcast_keeps_its_address_but_is_never_a_connectable_twin() {
        use super::*;
        let address = Ipv4Addr::new(192, 0, 2, 1);
        let data = HashMap::from([(COMPANY_ID, busy_address_data(Some(address)))]);
        assert!(is_busy(&data));
        assert!(!is_extended(&data));
        assert_eq!(address_in(&data), Some(address));
        assert!(!is_busy(&HashMap::from([(
            COMPANY_ID,
            address_data(Some(address))
        )])));
        assert!(!is_busy(&HashMap::from([(
            COMPANY_ID,
            extended_address_data(Some(address))
        )])));
    }
    use super::*;

    /// The round trip both halves depend on.
    #[test]
    fn an_address_survives_the_advertisement() {
        let address = Ipv4Addr::new(192, 168, 1, 42);
        let data = HashMap::from([(COMPANY_ID, address_data(Some(address)))]);
        assert_eq!(address_in(&data), Some(address));
        assert!(has_address_field(&data));
    }

    /// A robot with no wifi is distinguishable from one that never spoke about addresses: both
    /// have no address, and only one carried the field.
    #[test]
    fn no_wifi_is_a_present_field_and_no_address() {
        let data = HashMap::from([(COMPANY_ID, address_data(None))]);
        assert_eq!(address_in(&data), None);
        assert!(has_address_field(&data));

        let nothing = HashMap::new();
        assert_eq!(address_in(&nothing), None);
        assert!(!has_address_field(&nothing));
    }

    /// The extended twin reads as the same address, and is the only one that says it is the twin.
    #[test]
    fn the_extended_twin_carries_the_same_address() {
        let address = Ipv4Addr::new(192, 168, 1, 42);
        let legacy = HashMap::from([(COMPANY_ID, address_data(Some(address)))]);
        let extended = HashMap::from([(COMPANY_ID, extended_address_data(Some(address)))]);
        assert_eq!(address_in(&extended), Some(address));
        assert!(has_address_field(&extended));
        assert!(is_extended(&extended));
        assert!(!is_extended(&legacy));
    }

    /// Four bytes, or four and the mark. Anything else is another vendor using `0xFFFF`, or a
    /// format this client does not know, and either way it is not an address.
    #[test]
    fn a_payload_of_the_wrong_length_is_not_an_address() {
        let mut five = vec![1; 4];
        five.push(0xff);
        let data = HashMap::from([(COMPANY_ID, five)]);
        assert_eq!(address_in(&data), None, "five bytes without the mark");
        assert!(!is_extended(&data));
        for length in [0, 1, 3, 6, 16] {
            let data = HashMap::from([(COMPANY_ID, vec![1; length])]);
            assert_eq!(address_in(&data), None, "{length} bytes");
            assert!(!has_address_field(&data), "{length} bytes");
        }
    }

    /// What macOS reports once it has merged a robot's two advertisements into one device.
    #[test]
    fn a_joined_field_keeps_its_address() {
        let address = Ipv4Addr::new(192, 168, 10, 148);
        let legacy = address_data(Some(address));
        let twin = extended_address_data(Some(address));
        for joined in [
            [legacy.clone(), twin.clone()].concat(),
            [twin.clone(), legacy.clone()].concat(),
        ] {
            let data = HashMap::from([(COMPANY_ID, joined.clone())]);
            assert_eq!(address_in(&data), Some(address), "{joined:02x?}");
            assert!(has_address_field(&data));
            assert!(is_extended(&data), "the join includes the twin");
            assert!(!is_busy(&data));
        }
        // Exactly the bytes seen on the Mac.
        let seen = HashMap::from([(
            COMPANY_ID,
            vec![0xc0, 0xa8, 0x0a, 0x94, 0xc0, 0xa8, 0x0a, 0x94, 0x01],
        )]);
        assert_eq!(address_in(&seen), Some(address));

        let unassigned = [address_data(None), extended_address_data(None)].concat();
        let data = HashMap::from([(COMPANY_ID, unassigned)]);
        assert_eq!(address_in(&data), None);
        assert!(
            has_address_field(&data),
            "joined, and still saying `0.0.0.0`"
        );

        let moved = [
            legacy,
            extended_address_data(Some(Ipv4Addr::new(192, 168, 10, 149))),
        ]
        .concat();
        let data = HashMap::from([(COMPANY_ID, moved)]);
        assert_eq!(
            address_in(&data),
            None,
            "two addresses, and no telling which is current"
        );
        assert!(!is_extended(&data));
    }

    /// The field is a fifth of the advertisement, and the budget in this module's docs is the
    /// reason nothing else fits. Asserted so that a payload that grows has to come back here.
    #[test]
    fn the_payload_fits_the_budget() {
        const FLAGS: usize = 3;
        const SERVICE_UUID: usize = 2 + 16;
        const MANUFACTURER_HEADER: usize = 2 + 2;
        let spent = FLAGS + SERVICE_UUID + MANUFACTURER_HEADER + address_data(None).len();
        assert!(spent <= 31, "{spent} bytes of a 31-byte advertisement");
    }
}
