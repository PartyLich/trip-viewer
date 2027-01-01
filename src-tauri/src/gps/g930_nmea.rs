//! The `.NMEA` file a Wolf Box G930 writes beside each clip.
//!
//! It has the same fixes as the clip itself (see [`super::g930`]), only finer:
//! speed to 0.01 knots instead of 1 km/h, heading to 0.01° instead of 2°, and
//! altitude to 0.1 m instead of 1 m. Each second has a GGA sentence (altitude)
//! and then an RMC one (the rest).

use super::thinkware::{nmea_sentence, parse_rmc};
use crate::model::GpsPoint;
use crate::scan::naming::is_g930;
use std::path::{Path, PathBuf};

/// Both sources round the same `ddmm.mmmmm`, so they only differ by float error.
const SAME_PLACE_DEG: f64 = 1e-7;

pub(super) struct Row {
    /// UTC hour, minute and second.
    clock: [u8; 3],
    /// Its time in the video isn't known.
    point: GpsPoint,
    altitude_m: Option<f64>,
}

pub(super) fn file_beside(clip: &Path) -> Option<PathBuf> {
    ["NMEA", "nmea"]
        .iter()
        .map(|ext| clip.with_extension(ext))
        .find(|file| is_g930(clip) && file.is_file())
}

/// Empty without a file. The clip's own GPS is enough to go on, so a file that
/// can't be read isn't an error either.
pub(super) fn rows_for_clip(clip: &Path) -> Vec<Row> {
    let Some(file) = file_beside(clip) else {
        return vec![];
    };
    match std::fs::read(&file) {
        Ok(text) => parse(&text),
        Err(e) => {
            eprintln!("g930 gps: can't read {}: {e}", file.display());
            vec![]
        }
    }
}

fn parse(text: &[u8]) -> Vec<Row> {
    let mut altitude = None;
    let mut rows = Vec::new();
    for line in text.split(|&b| b == b'\n') {
        if let Some(gga) = nmea_sentence(line, b"GGA,") {
            altitude = clock(gga).zip(gga.split(',').nth(9).and_then(|f| f.parse().ok()));
        } else if let Some((clock, point)) =
            nmea_sentence(line, b"RMC,").and_then(clock).zip(parse_rmc(line, 0.0))
        {
            let altitude_m = altitude.filter(|(at, _)| *at == clock).map(|(_, metres)| metres);
            rows.push(Row { clock, point, altitude_m });
        }
    }
    rows
}

/// `hhmmss.sss` from a sentence's first field.
fn clock(sentence: &str) -> Option<[u8; 3]> {
    let time = sentence.split(',').nth(1)?;
    let pair = |at: usize| time.get(at..at + 2)?.parse().ok();
    Some([pair(0)?, pair(2)?, pair(4)?])
}

/// Take the finer values from the row for the same second and place, if any.
pub(super) fn refine(point: &mut GpsPoint, point_clock: [u8; 3], rows: &[Row]) {
    let same = |a: f64, b: f64| (a - b).abs() < SAME_PLACE_DEG;
    let Some(row) = rows.iter().find(|row| {
        row.clock == point_clock
            && same(row.point.lat, point.lat)
            && same(row.point.lon, point.lon)
    }) else {
        return;
    };
    point.speed_mps = row.point.speed_mps;
    point.heading_deg = row.point.heading_deg;
    point.altitude_m = row.altitude_m.unwrap_or(point.altitude_m);
}

#[cfg(test)]
mod tests {
    use super::super::g930::{extract, extract_complete, tests::record};
    use super::*;
    use crate::gps::mp4_samples::test_support::write_clip;

    fn sentence(body: &str) -> String {
        let sum = body.bytes().fold(0u8, |sum, b| sum ^ b);
        format!("${body}*{sum:02X}\r\n")
    }

    fn gga(time: &str, altitude: &str) -> String {
        sentence(&format!("GPGGA,{time},4530.0,N,01030.0,E,1,09,1.2,{altitude},M,-9.5,M,,"))
    }

    fn rmc(time: &str, status: &str, lat: &str, knots: &str) -> String {
        sentence(&format!("GPRMC,{time},{status},{lat},N,01030.0,E,{knots},251.96,100126,,,A,V"))
    }

    /// A clip with fixes at 10:00:00 and 10:00:01, and its `.NMEA` file.
    fn clip(nmea: Option<(&str, &str)>) -> (tempfile::TempDir, PathBuf) {
        let mut records = [record(4530.0, 1030.0, 36, 90), record(4530.1, 1030.0, 36, 90)];
        for (second, r) in records.iter_mut().enumerate() {
            r[0x19..0x1c].copy_from_slice(&[10, 0, second as u8]);
        }
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("CH1-20260110-040000[G].mp4");
        std::fs::copy(write_clip(b"meta", &records, 2000).path(), &path).unwrap();
        if let Some((ext, text)) = nmea {
            std::fs::write(path.with_extension(ext), text).unwrap();
        }
        (dir, path)
    }

    /// Speed (rounded to 0.1 m/s), heading and altitude of each point.
    fn motion(nmea: Option<(&str, &str)>) -> Vec<(f64, f64, f64)> {
        let (_dir, path) = clip(nmea);
        let points = extract(&path).unwrap();
        assert_eq!(points, extract_complete(&path).unwrap());
        assert_eq!(points.iter().map(|p| p.t_offset_s).collect::<Vec<_>>(), [0.0, 1.0]);
        let round = |v: f64| (v * 10.0).round() / 10.0;
        points.iter().map(|p| (round(p.speed_mps), p.heading_deg, p.altitude_m)).collect()
    }

    const OWN: (f64, f64, f64) = (10.0, 90.0, -12.0);

    #[test]
    fn rows_refine_the_points_of_the_same_second() {
        // The first row is from before the clip's first fix, as on the camera.
        let text = rmc("095959.000", "A", "4530.0", "1.00")
            + &gga("100000.000", "545.4")
            + &rmc("100000.000", "A", "4530.0", "19.4384")
            + &gga("100000.000", "999.9")
            + &rmc("100001.999", "A", "4530.1", "38.8769");
        for ext in ["NMEA", "nmea"] {
            // The last GGA is from another second, so its altitude isn't used.
            assert_eq!(motion(Some((ext, &text))), [(10.0, 251.96, 545.4), (20.0, 251.96, -12.0)]);
        }
    }

    #[test]
    fn rows_that_do_not_fit_leave_the_clips_own_gps() {
        let moved = rmc("100000.000", "A", "4531.0", "50.00");
        let void = rmc("100000.000", "V", "4530.0", "50.00");
        let damaged = rmc("100000.000", "A", "4530.0", "50.00").replace("50.00", "51.00");
        let cut = &rmc("100000.000", "A", "4530.0", "50.00")[..30];
        for text in [&moved, &void, &damaged, cut, "", "\u{0}\u{fffd}$,\n$GPRMC,*00"] {
            assert_eq!(motion(Some(("NMEA", text))), [OWN, OWN], "{text:?}");
        }
        assert_eq!(motion(None), [OWN, OWN]);
    }

    #[test]
    fn only_g930_clips_have_one() {
        let dir = tempfile::tempdir().unwrap();
        std::fs::write(dir.path().join("2026_03_15_173951_02_F.NMEA"), "").unwrap();
        assert!(file_beside(&dir.path().join("2026_03_15_173951_02_F.MP4")).is_none());
        let (_dir, path) = clip(Some(("NMEA", "")));
        assert!(file_beside(&path).is_some());
    }
}
