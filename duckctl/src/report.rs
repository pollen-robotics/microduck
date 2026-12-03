//! `duckctl report`: read what a robot says about itself and send it to the microduck reports drop
//! box, which keeps it for the team and answers with a short ID to quote.
//!
//! **The same report the phone app sends** (`microduck-app/src/robot/report.ts`), field for field,
//! so the team reads one shape whichever way it came: `kind` and `version`, a `source`, the
//! person's `user_note`, one key under `robot` per call, `logs` by unit (and `robotd`'s from the
//! boot before, under `logs_previous_boot`), and `errors` for every
//! call that failed — written down rather than failing the report, because a robot that cannot
//! answer half of these is the robot somebody wants help with. The drop box's README
//! (huggingface.co/spaces/pollen-robotics/microduck-reports) describes the shape.
//!
//! **Several calls on one link**, which nothing else in this tool does: every other command sends
//! one request and prints one answer. They go one at a time, each waiting for its own answer by
//! `id`, after the same authentication every command does.
//!
//! **Left out on purpose**, as the app does: the Hugging Face username (only whether the robot is
//! signed in), the wifi MAC and the IPv6 address, and each gamepad's MAC.

use std::time::Duration;

use btleplug::api::Characteristic;
use btleplug::platform::Peripheral;
use duck_ble::framing::Reassembler;
use duck_ipc_proto::method;
use serde_json::{Value, json};

use super::{REPLY_TIMEOUT, SLOW_REPLY_TIMEOUT, Waited, next_chunk, open_line, send_line};

/// The drop box. Public, so this tool holds no token; it writes to a private dataset with its own.
/// `DUCK_REPORTS_URL` points it elsewhere, for trying a change to the Space locally.
pub const REPORTS_URL: &str = "https://pollen-robotics-microduck-reports.hf.space/report";

/// Per unit, as the app reads: `robotd` and anything not simply running get the long tail, enough
/// to see a restart loop; a daemon that is running gets the short one. The robot caps each answer
/// at `MAX_LOG_BYTES` too, so even every unit at its cap stays under the drop box's 1 MB.
const LOG_LINES: u32 = 200;
const QUIET_LOG_LINES: u32 = 100;

/// One open, authenticated link, and the next request id on it.
pub struct Link<'a, S> {
    pub peripheral: &'a Peripheral,
    pub request: &'a Characteristic,
    pub notifications: &'a mut S,
    pub secure: &'a mut Option<duck_auth::Session>,
    pub verbose: bool,
    pub next_id: u64,
}

impl<S> Link<'_, S>
where
    S: futures::Stream<Item = btleplug::api::ValueNotification> + Unpin,
{
    /// One call: its `result`, or the sentence it failed with.
    async fn call(
        &mut self,
        method: &str,
        params: Value,
        timeout: Duration,
    ) -> Result<Value, String> {
        self.next_id += 1;
        let id = self.next_id;
        let line =
            json!({ "jsonrpc": "2.0", "id": id, "method": method, "params": params }).to_string();
        if self.verbose {
            eprintln!("→ {line}");
        }
        send_line(self.peripheral, self.request, self.secure, &line)
            .await
            .map_err(|e| e.to_string())?;

        let mut reassembler = Reassembler::for_replies();
        // Idle, not total, as everywhere else in this tool: a robot still sending is working.
        let mut deadline = tokio::time::Instant::now() + timeout;
        loop {
            let notification = match next_chunk(self.peripheral, self.notifications, deadline).await
            {
                Waited::Chunk(notification) => notification,
                Waited::Dropped => return Err("the link went down".into()),
                Waited::Silent => return Err(format!("no answer within {timeout:?}")),
            };
            deadline = tokio::time::Instant::now() + timeout;
            for line in reassembler
                .push(&notification.value)
                .map_err(|e| e.to_string())?
            {
                let line = match self.secure.as_mut() {
                    Some(session) => open_line(session, &line).map_err(|e| e.to_string())?,
                    None => line,
                };
                if self.verbose {
                    eprintln!("← {}", truncate(&line, 300));
                }
                let value: Value = serde_json::from_str(&line).map_err(|e| e.to_string())?;
                // A notification (no id), or a late answer to something else: not ours.
                if value["id"] != json!(id) {
                    continue;
                }
                if let Some(error) = value.get("error") {
                    return Err(error["message"]
                        .as_str()
                        .map_or_else(|| error.to_string(), str::to_owned));
                }
                return Ok(value["result"].clone());
            }
        }
    }
}

fn truncate(line: &str, max: usize) -> String {
    match line.char_indices().nth(max) {
        Some((at, _)) => format!("{}…", &line[..at]),
        None => line.to_owned(),
    }
}

/// Reads every part of the report, saying what it is reading on stderr.
pub async fn collect<S>(link: &mut Link<'_, S>, note: &str) -> Value
where
    S: futures::Stream<Item = btleplug::api::ValueNotification> + Unpin,
{
    let mut robot = serde_json::Map::new();
    let mut errors = serde_json::Map::new();

    let calls: [(&str, &str, &str, Value); 11] = [
        (
            "greeting",
            "saying hello",
            method::HELLO,
            json!({ "api_version": duck_ipc_proto::API_VERSION }),
        ),
        (
            "system_info",
            "asking its name",
            method::SYSTEM_INFO,
            json!({}),
        ),
        (
            "health",
            "reading its health",
            method::ROBOT_HEALTH,
            json!({}),
        ),
        (
            "services",
            "checking its services",
            method::SYSTEM_SERVICES,
            json!({}),
        ),
        (
            "os_status",
            "checking its software",
            method::OS_STATUS,
            json!({}),
        ),
        (
            "net_status",
            "checking its wifi",
            method::NET_STATUS,
            json!({}),
        ),
        (
            "account",
            "checking its account",
            method::ACCOUNT_STATUS,
            json!({}),
        ),
        (
            "vetbook",
            "opening the vet book",
            method::ROBOT_VETBOOK,
            json!({}),
        ),
        // "It walks wrong" starts here: which policy is in each slot, whether a load failed, and
        // walk or roller.
        (
            "policies",
            "checking its policies",
            method::ROBOT_POLICIES,
            json!({}),
        ),
        ("mode", "checking its mode", method::ROBOT_MODE, json!({})),
        (
            "pads",
            "checking its gamepads",
            method::PAD_STATUS,
            json!({}),
        ),
    ];
    for (key, what, method, params) in calls {
        eprintln!("· {what}");
        match link.call(method, params, REPLY_TIMEOUT).await {
            Ok(result) => {
                robot.insert(key.to_owned(), result);
            }
            Err(e) => {
                errors.insert(key.to_owned(), e.into());
            }
        }
    }
    redact(&mut robot);

    let mut logs = serde_json::Map::new();
    for (unit, lines) in log_plan(robot.get("services")) {
        eprintln!("· reading the {unit} log");
        read_log(link, &unit, lines, 0, &mut logs, &mut errors).await;
    }
    // What robotd said before a crash, a brown-out or a reboot, which this boot's log starts after.
    let mut logs_previous_boot = serde_json::Map::new();
    eprintln!("· reading the log from before its last restart");
    read_log(
        link,
        "robotd",
        LOG_LINES,
        -1,
        &mut logs_previous_boot,
        &mut errors,
    )
    .await;

    json!({
        "kind": "microduck-report",
        "version": 1,
        "source": "duckctl",
        "created_at": now_rfc3339(),
        "client": {
            "version": env!("CARGO_PKG_VERSION"),
            "platform": format!("{} {}", std::env::consts::OS, std::env::consts::ARCH),
        },
        "user_note": note.trim(),
        "robot": robot,
        "logs": logs,
        "logs_previous_boot": logs_previous_boot,
        "errors": errors,
    })
}

/// One unit's journal into `into`, keyed by the unit the robot resolved; a failure into `errors`.
async fn read_log<S>(
    link: &mut Link<'_, S>,
    unit: &str,
    lines: u32,
    boot: i32,
    into: &mut serde_json::Map<String, Value>,
    errors: &mut serde_json::Map<String, Value>,
) where
    S: futures::Stream<Item = btleplug::api::ValueNotification> + Unpin,
{
    let params = json!({ "unit": unit, "lines": lines, "boot": boot });
    match link
        .call(method::SYSTEM_LOGS, params, SLOW_REPLY_TIMEOUT)
        .await
    {
        Ok(result) => {
            let name = result["unit"].as_str().unwrap_or(unit).to_owned();
            into.insert(
                name,
                json!({ "lines": result["lines"], "truncated": result["truncated"] }),
            );
        }
        Err(e) => {
            let key = if boot == 0 {
                "logs"
            } else {
                "logs_previous_boot"
            };
            errors.insert(format!("{key}:{unit}"), e.into());
        }
    }
}

/// Which logs, and how much of each: `robotd` first, then every installed daemon — the long tail
/// for one not simply running, since a unit stuck restarting is usually the story, and the short
/// one for the rest, since a daemon can run and still be the problem (a gamepad that will not
/// drive is `padd`, up and unhappy). Absent units are not installed: there is no log to ask for.
fn log_plan(services: Option<&Value>) -> Vec<(String, u32)> {
    let mut plan = vec![("robotd".to_owned(), LOG_LINES)];
    for service in services.and_then(Value::as_array).into_iter().flatten() {
        let (Some(unit), Some(state)) = (service["unit"].as_str(), service["state"].as_str())
        else {
            continue;
        };
        // The robot says `robotd.service`; `robotd` above is the same unit, read once.
        let unit = unit.strip_suffix(".service").unwrap_or(unit);
        if state == "absent" || plan.iter().any(|(u, _)| u == unit) {
            continue;
        }
        let lines = if state == "active" {
            QUIET_LOG_LINES
        } else {
            LOG_LINES
        };
        plan.push((unit.to_owned(), lines));
    }
    plan
}

/// Takes out what the report has no use for and the person did not mean to send.
fn redact(robot: &mut serde_json::Map<String, Value>) {
    if let Some(Value::Object(net)) = robot.get_mut("net_status") {
        net.remove("mac");
        net.remove("ip6");
    }
    // A gamepad's address identifies it as well as the wifi one does; its name and state are what
    // a pad problem needs.
    if let Some(pads) = robot
        .get_mut("pads")
        .and_then(|p| p.get_mut("pads"))
        .and_then(Value::as_array_mut)
    {
        for pad in pads.iter_mut().filter_map(Value::as_object_mut) {
            pad.remove("mac");
        }
    }
    if let Some(account) = robot.remove("account") {
        robot.insert(
            "account".to_owned(),
            json!({
                "signed_in": !account["account"].is_null(),
                "signing_in": !account["login"].is_null(),
                "last_error": account["last_error"],
            }),
        );
    }
}

/// UTC, to the second, without a date crate for one timestamp.
fn now_rfc3339() -> String {
    rfc3339(
        std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map_or(0, |d| d.as_secs()),
    )
}

/// Seconds since the epoch as `YYYY-MM-DDTHH:MM:SSZ`.
fn rfc3339(secs: u64) -> String {
    let (days, rem) = (secs / 86_400, secs % 86_400);
    // Howard Hinnant's civil_from_days.
    let z = days as i64 + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z.rem_euclid(146_097);
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let day = doy - (153 * mp + 2) / 5 + 1;
    let month = if mp < 10 { mp + 3 } else { mp - 9 };
    let year = yoe + era * 400 + i64::from(month <= 2);
    format!(
        "{year:04}-{month:02}-{day:02}T{:02}:{:02}:{:02}Z",
        rem / 3600,
        rem % 3600 / 60,
        rem % 60
    )
}

/// Sends it; the ID the drop box gave it, or a sentence worth printing.
pub async fn send(report: &Value) -> Result<String, String> {
    let url = std::env::var("DUCK_REPORTS_URL").unwrap_or_else(|_| REPORTS_URL.to_owned());
    let response = reqwest::Client::new()
        .post(&url)
        .json(report)
        .timeout(Duration::from_secs(60))
        .send()
        .await
        .map_err(|e| format!("the report could not be sent to {url}: {e}"))?;
    let status = response.status();
    let body: Value = response.json().await.unwrap_or(Value::Null);
    match body["id"].as_str() {
        Some(id) if status.is_success() => Ok(id.to_owned()),
        _ => Err(body["error"].as_str().map_or_else(
            // A Space that is waking up answers with a page, not JSON.
            || format!("the drop box answered HTTP {status}; try again in a minute"),
            str::to_owned,
        )),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reads_every_installed_unit_longest_where_not_simply_running() {
        let services = json!([
            { "unit": "robotd", "state": "active" },
            { "unit": "mediad", "state": "restarting" },
            { "unit": "tofd", "state": "failed" },
            { "unit": "padd", "state": "absent" },
            { "unit": "configd", "state": "active" },
            { "unit": "robotd.service", "state": "active" },
        ]);
        let plan = |s| {
            log_plan(s)
                .into_iter()
                .map(|(u, n)| format!("{u}:{n}"))
                .collect::<Vec<_>>()
        };
        assert_eq!(
            plan(Some(&services)),
            ["robotd:200", "mediad:200", "tofd:200", "configd:100"]
        );
        assert_eq!(plan(None), ["robotd:200"]);
    }

    #[test]
    fn keeps_whether_signed_in_but_never_who() {
        let mut robot = serde_json::Map::new();
        robot.insert(
            "account".into(),
            json!({ "account": { "username": "someone" }, "login": null, "last_error": null }),
        );
        robot.insert(
            "net_status".into(),
            json!({ "ssid": "home", "mac": "aa:bb", "ip6": "fe80::1", "ip4": "10.0.0.2" }),
        );
        robot.insert(
            "pads".into(),
            json!({ "driver": "active", "pads": [{ "name": "Pro Controller", "mac": "cc:dd" }] }),
        );
        redact(&mut robot);
        let text = serde_json::to_string(&robot).unwrap();
        assert!(!text.contains("someone"), "{text}");
        assert!(!text.contains("aa:bb") && !text.contains("fe80"), "{text}");
        assert!(!text.contains("cc:dd"), "{text}");
        assert_eq!(robot["pads"]["pads"][0]["name"], json!("Pro Controller"));
        assert_eq!(robot["account"]["signed_in"], json!(true));
        assert_eq!(robot["net_status"]["ip4"], json!("10.0.0.2"));
    }

    #[test]
    fn dates_are_utc_rfc3339() {
        // The epoch, a leap day, the turn of a century that is a leap year, and today's shape.
        assert_eq!(rfc3339(0), "1970-01-01T00:00:00Z");
        assert_eq!(rfc3339(951_782_400), "2000-02-29T00:00:00Z");
        assert_eq!(rfc3339(1_709_210_096), "2024-02-29T12:34:56Z");
        assert_eq!(rfc3339(1_798_761_599), "2026-12-31T23:59:59Z");
        assert_eq!(now_rfc3339().len(), 20);
    }
}
