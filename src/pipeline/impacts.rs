//! Impacts in every town from both channels' labelled explosions: the ground truth for the
//! ETA backtest and the refit. Written to data/impacts.json.

use super::geocode::Places;
use super::label::{self, Labelled};
use super::{CHANNELS, IMPACTS};
use anyhow::Result;
use chrono::{DateTime, Duration, Local, NaiveTime, TimeZone, Utc};
use serde::Serialize;
use std::collections::BTreeSet;

/// Not an explosion of its own but news of one already reported.
static AFTER: std::sync::LazyLock<regex::Regex> = std::sync::LazyLock::new(|| {
    regex::Regex::new(
        r"момент|\bдим\w*|після вибух|звук\w* вибух|наслід|постраждал|\bзмі\b|місці вибух|\bтеж\b|\bтакож\b",
    )
    .unwrap()
});
/// "ЦЕНТР / ХУТОРИ / БУЧМИ ... ЧУЛИ ВИБУХ", "ВОРОНОВИЦЯ, ЛИПОВЕЦЬ, ІЛЛІНЦІ та ОРАТІВ чули": where it
/// was heard, minutes later, not where or when it hit.
static HEARD_LIST: std::sync::LazyLock<regex::Regex> = std::sync::LazyLock::new(|| {
    regex::Regex::new(r"(?s)[/,].*[/,].*\bчу(л|в)").unwrap()
});
/// The news channel's post this soon after an impact at the same place that vinnytsiappo
/// reported is the same impact told later ("ЦЕНТР / ... ЧУЛИ ВИБУХ" 5 min, "ВЛУЧАННЯ ... В
/// САМОМУ ЦЕНТРІ" 8 min after "Вінниця почула вибух"), not a second one.
/// Unless it says it is another one ("ЗНОВУ ... ВИБУХ", "ЩЕ ОДИН ВИБУХ").
const LATE_NEWS: Duration = Duration::minutes(10);
static AGAIN: std::sync::LazyLock<regex::Regex> = std::sync::LazyLock::new(|| {
    regex::Regex::new(r"знову|\bще\b|повторн|другий").unwrap()
});
const NEWS: &str = "vinnytsiarealll";
/// Explosion posts at the same place this close together are one impact.
const MERGE: Duration = Duration::minutes(4);
/// Only impacts with a jet Shahed reported this shortly before: older attacks and other
/// weapons are not what the model predicts.
const JET_WINDOW: Duration = Duration::minutes(20);

#[derive(Debug, Serialize)]
pub struct Impact {
    pub t: DateTime<Utc>,
    pub place: String,
    pub src: BTreeSet<&'static str>,
}

fn post_time(p: &Labelled) -> Option<DateTime<Utc>> {
    Some(
        DateTime::parse_from_rfc3339(&p.date)
            .ok()?
            .with_timezone(&Utc),
    )
}

/// "15:39 - У місті пролунав ВИБУХ" added by an edit: the real time, local (Kyiv).
fn note_time(p: &Labelled, posted: DateTime<Utc>) -> Option<DateTime<Utc>> {
    p.events
        .iter()
        .flat_map(|e| &e.times)
        .filter(|t| t.kind == "explosion")
        .find_map(|t| {
            let (h, m) = t.hhmm.split_once(':')?;
            let time = NaiveTime::from_hms_opt(h.parse().ok()?, m.parse().ok()?, 30)?;
            let day = posted.with_timezone(&Local).date_naive();
            let at = Local
                .from_local_datetime(&day.and_time(time))
                .earliest()?
                .with_timezone(&Utc);
            (at >= posted && at - posted <= Duration::hours(3)).then_some(at)
        })
}

pub fn build(places: &Places) -> Result<Vec<Impact>> {
    let mut raw = Vec::new();
    let mut jets = Vec::new();
    // The news channel's posts, to tell its ads reposted by vinnytsiappo.
    let mut news_texts = std::collections::HashSet::new();
    for ch in CHANNELS.iter().filter(|c| c.name == NEWS) {
        news_texts.extend(label::load(ch)?.into_iter().map(|p| p.text));
    }
    for ch in &CHANNELS {
        for p in label::load(ch)? {
            let Some(posted) = post_time(&p) else {
                continue;
            };
            // "МОМЕНТ СИЛЬНОГО ВИБУХУ У ВІННИЦІ": a video of an explosion already reported, posted
            // 10-30 min later; on its own it would be a second, made-up impact. So are the smoke
            // after it, the sound "the whole city heard", the casualties, the local media.
            let lower = p.text.to_lowercase();
            // "ВИБУХ у Вінницькому районі", "біля ЛІТИНА / ХМІЛЬНИКА": somewhere in a district or
            // one of two towns, not a hit on a town to time an ETA against.
            let explosions = p.events.iter().filter(|e| e.kind == "explosion").count();
            let video = AFTER.is_match(&lower)
                || HEARD_LIST.is_match(&lower)
                || lower.contains("район")
                || lower.contains("р-н")
                || explosions > 1;
            // The news channel's ad reposted by vinnytsiappo is the news channel's post.
            let again = AGAIN.is_match(&lower);
            let src = if news_texts.contains(&p.text) {
                NEWS
            } else {
                ch.name
            };
            for e in &p.events {
                let target = e.target.as_deref().map(|n| places.canonical(n));
                match e.kind.as_str() {
                    "explosion" => {
                        if video {
                            continue;
                        }
                        if let Some(t) = target.filter(|t| places.town(t).is_some()) {
                            raw.push((
                                note_time(&p, posted).unwrap_or(posted),
                                t.to_owned(),
                                src,
                                again,
                            ));
                        }
                    }
                    "track" | "shelter" if e.jet == Some(true) => {
                        let has_place = target
                            .into_iter()
                            .chain(e.via.iter().map(String::as_str))
                            .any(|n| places.town(n).is_some());
                        if has_place {
                            jets.push(posted);
                        }
                    }
                    _ => {}
                }
            }
        }
    }
    raw.sort_by_key(|r| r.0);
    let mut merged: Vec<Impact> = Vec::new();
    for (t, place, ch, again) in raw {
        match merged
            .iter_mut()
            .find(|m| {
                m.place == place
                    && ((t - m.t).abs() <= MERGE
                        || (ch == NEWS
                            && !again
                            && m.src.iter().any(|s| *s != NEWS)
                            && t >= m.t
                            && t - m.t <= LATE_NEWS))
            })
        {
            Some(m) => {
                m.t = m.t.min(t);
                m.src.insert(ch);
            }
            None => merged.push(Impact {
                t,
                place,
                src: BTreeSet::from([ch]),
            }),
        }
    }
    merged.retain(|m| jets.iter().any(|j| *j >= m.t - JET_WINDOW && *j < m.t));
    Ok(merged)
}

/// Rebuilds data/impacts.json; returns how many impacts there are.
pub fn update() -> Result<usize> {
    let impacts = build(&Places::load()?)?;
    std::fs::write(IMPACTS, serde_json::to_string_pretty(&impacts)?)?;
    Ok(impacts.len())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn not_a_hit(text: &str) -> bool {
        let lower = text.to_lowercase();
        AFTER.is_match(&lower) || HEARD_LIST.is_match(&lower) || lower.contains("р-н")
    }

    #[test]
    fn news_of_an_explosion_is_not_another() {
        for text in [
            "СИЛЬНА ПОЖЕЖА НА МІСЦІ ВИБУХУ У ВІННИЦІ",
            "ВІННИЦЯ ТЕЖ ВІДЧУЛА ДУЖЕ СИЛЬНИЙ ВИБУХ",
            "Могилів Подільський р-н також почув 💥",
            "Жмеринський р-н почули 💥",
            "ВОРОНОВИЦЯ, ЛИПОВЕЦЬ, ІЛЛІНЦІ та ОРАТІВ чули ВИБУХ",
            "Вишенька / Центр / Старе місто / Масложир чули ВИБУХ 💥",
        ] {
            assert!(not_a_hit(text), "{text}");
        }
        for text in [
            "Вінниця почула потужний вибух",
            "У ВАПНЯРЦІ пролунали ТРИ ВИБУХИ та почалась сильна пожежа",
            "ЗНОВУ ДУЖЕ СИЛЬНИЙ ВИБУХ У ВІННИЦІ",
            "❗️ВІННИЦЯ, вибух",
        ] {
            assert!(!not_a_hit(text), "{text}");
        }
        assert!(AGAIN.is_match("ще один дуже сильний вибух у вінниці"));
    }
}
