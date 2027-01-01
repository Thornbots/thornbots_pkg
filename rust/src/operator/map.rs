// Copyright 2026 Thornbots
//
// This program is free software: you can redistribute it and/or modify
// it under the terms of the GNU General Public License as published by
// the Free Software Foundation, either version 3 of the License, or
// (at your option) any later version.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
// GNU General Public License for more details.
//
// You should have received a copy of the GNU General Public License
// along with this program.  If not, see <https://www.gnu.org/licenses/>.

//! Occupancy maps: a YAML file beside an 8-bit PGM whose first row is the map's top.

use std::path::Path;

use yaml_rust2::yaml::Hash;
use yaml_rust2::{Yaml, YamlLoader};

use crate::operator::error::{read_text, write_file, Error, Result};
use crate::operator::field::{angle, transform, Pose};
use crate::operator::python;

pub const UNKNOWN: u8 = 205;
pub const FREE: u8 = 254;
pub const OCCUPIED: u8 = 0;

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Raster {
    pub width: usize,
    pub height: usize,
    pub pixels: Vec<u8>,
}

impl Raster {
    pub fn filled(width: usize, height: usize, value: u8) -> Self {
        Self {
            width,
            height,
            pixels: vec![value; width * height],
        }
    }

    pub fn at(&self, row: usize, column: usize) -> u8 {
        self.pixels[row * self.width + column]
    }

    pub fn to_pgm(&self) -> Vec<u8> {
        let mut out = format!("P5\n{} {}\n255\n", self.width, self.height).into_bytes();
        out.extend(&self.pixels);
        out
    }

    fn from_pgm(data: &[u8]) -> Option<Self> {
        let mut at = 0;
        let mut token = || {
            while data.get(at)?.is_ascii_whitespace() || data[at] == b'#' {
                at += match data[at] {
                    b'#' => data[at..].iter().position(|&b| b == b'\n')?,
                    _ => 1,
                };
            }
            let length = data[at..].iter().position(u8::is_ascii_whitespace)?;
            at += length;
            std::str::from_utf8(&data[at - length..at]).ok()
        };
        if token()? != "P5" {
            return None;
        }
        let (width, height): (usize, usize) = (token()?.parse().ok()?, token()?.parse().ok()?);
        if token()? != "255" {
            return None;
        }
        // One whitespace byte ends the header.
        let pixels = data.get(at + 1..)?.get(..width.checked_mul(height)?)?;
        Some(Self {
            width,
            height,
            pixels: pixels.to_vec(),
        })
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct MapInfo {
    /// Everything in the file, so that rewriting it keeps keys we don't read.
    fields: Hash,
    /// m
    pub resolution: f64,
    /// The lower left corner.
    pub origin: Pose,
    pub free_thresh: f64,
}

fn yaml_key(name: &str) -> Yaml {
    Yaml::String(name.into())
}

fn yaml_number(value: &Yaml) -> Option<f64> {
    match value {
        Yaml::Integer(value) => Some(*value as f64),
        value => value.as_f64(),
    }
}

impl MapInfo {
    pub fn new(image: &str, resolution: f64, origin: Pose) -> Self {
        let mut fields = Hash::new();
        for (name, value) in [
            ("image", Yaml::String(image.into())),
            ("mode", Yaml::String("trinary".into())),
            ("negate", Yaml::Integer(0)),
            ("occupied_thresh", real(0.65)),
            ("free_thresh", real(0.196)),
            ("resolution", real(resolution)),
            ("origin", Yaml::Array(origin.map(real).to_vec())),
        ] {
            fields.insert(yaml_key(name), value);
        }
        Self {
            fields,
            resolution,
            origin,
            free_thresh: 0.196,
        }
    }

    fn parse(text: &str) -> Result<Self> {
        let documents =
            YamlLoader::load_from_str(text).map_err(|e| Error::invalid(e.to_string()))?;
        let Some(Yaml::Hash(fields)) = documents.into_iter().next() else {
            return Err(Error::invalid("map metadata must be a mapping"));
        };
        let get = |name: &str| {
            fields
                .get(&yaml_key(name))
                .ok_or_else(|| Error::missing_key(name))
        };
        let number = |value: &Yaml| {
            yaml_number(value).ok_or_else(|| Error::invalid("map metadata must be numbers"))
        };
        let resolution = number(get("resolution")?)?;
        let origin = get("origin")?
            .as_vec()
            .ok_or_else(|| Error::invalid("invalid map origin or occupancy thresholds"))?
            .iter()
            .map(number)
            .collect::<Result<Vec<_>>>()?;
        let free_thresh = number(get("free_thresh")?)?;
        let occupied_thresh = number(get("occupied_thresh")?)?;
        let values = [resolution, free_thresh, occupied_thresh];
        if !values.iter().chain(&origin).all(|v| v.is_finite()) || resolution <= 0.0 {
            return Err(Error::invalid(
                "map metadata must be finite with positive resolution",
            ));
        }
        let ordered = 0.0 <= free_thresh && free_thresh < occupied_thresh && occupied_thresh <= 1.0;
        let (Ok(origin), true) = (<Pose>::try_from(origin), ordered) else {
            return Err(Error::invalid("invalid map origin or occupancy thresholds"));
        };
        let trinary = get("mode").map_or(true, |mode| mode.as_str() == Some("trinary"));
        let negated = get("negate").is_ok_and(|negate| match negate {
            Yaml::Boolean(negate) => *negate,
            negate => yaml_number(negate) != Some(0.0),
        });
        if !trinary || negated {
            return Err(Error::invalid("expected non-negated trinary occupancy map"));
        }
        Ok(Self {
            resolution,
            origin,
            free_thresh,
            fields,
        })
    }

    fn image(&self) -> Result<&str> {
        self.fields
            .get(&yaml_key("image"))
            .and_then(Yaml::as_str)
            .ok_or_else(|| Error::missing_key("image"))
    }

    fn with(&self, image: &str, origin: Pose) -> Self {
        let mut fields = self.fields.clone();
        fields.insert(yaml_key("image"), Yaml::String(image.into()));
        fields.insert(yaml_key("origin"), Yaml::Array(origin.map(real).to_vec()));
        Self {
            fields,
            origin,
            ..*self
        }
    }

    /// Block style with sorted keys, as `yaml.safe_dump` writes.
    pub fn to_yaml(&self) -> String {
        let mut lines: Vec<_> = self
            .fields
            .iter()
            .map(|(key, value)| match value {
                Yaml::Array(items) if !items.is_empty() => {
                    let items: String =
                        items.iter().map(|v| format!("\n- {}", scalar(v))).collect();
                    format!("{}:{items}\n", scalar(key))
                }
                value => format!("{}: {}\n", scalar(key), scalar(value)),
            })
            .collect();
        lines.sort();
        lines.concat()
    }

    pub fn write(&self, raster: &Raster, base: &Path) -> Result {
        write_file(&base.with_extension("pgm"), raster.to_pgm())?;
        write_file(&base.with_extension("yaml"), self.to_yaml())
    }
}

fn real(value: f64) -> Yaml {
    Yaml::Real(python::float(value))
}

fn scalar(value: &Yaml) -> String {
    match value {
        Yaml::Real(text) => {
            let text = value.as_f64().map_or_else(|| text.clone(), python::float);
            // YAML 1.1 reads 1e-05 as a string.
            match text.split_once('e') {
                Some((mantissa, exponent)) if !mantissa.contains('.') => {
                    format!("{mantissa}.0e{exponent}")
                }
                _ => text,
            }
        }
        Yaml::Integer(value) => value.to_string(),
        Yaml::Boolean(value) => value.to_string(),
        Yaml::String(text) => {
            let plain = text.starts_with(|c: char| c.is_ascii_alphabetic())
                && text
                    .chars()
                    .all(|c| c.is_ascii_alphanumeric() || "._-/ ".contains(c))
                && !text.ends_with(' ')
                && matches!(Yaml::from_str(text), Yaml::String(_))
                && !["yes", "no", "on", "off", "y", "n"].contains(&text.to_lowercase().as_str());
            if plain {
                text.clone()
            } else {
                format!("'{}'", text.replace('\'', "''"))
            }
        }
        Yaml::Array(_) => "[]".into(),
        _ => "null".into(),
    }
}

/// Reads `<base>.yaml` and the image it names.
pub fn read_map(base: &Path) -> Result<(MapInfo, Raster)> {
    let path = base.with_extension("yaml");
    let info = MapInfo::parse(&read_text(&path)?)?;
    let image = path.with_file_name(info.image()?);
    let data = std::fs::read(&image).map_err(|e| Error::file(&e, &image))?;
    let raster = Raster::from_pgm(&data).ok_or_else(|| {
        let image = python::quoted(&image.to_string_lossy());
        Error::invalid(format!("cannot read 8-bit binary PGM {image}"))
    })?;
    if raster.pixels.is_empty() {
        return Err(Error::invalid("empty occupancy image"));
    }
    Ok((info, raster))
}

/// The map moved by `correction` and resampled to an origin yaw of 0, as field.pgm.
pub fn rotate_grid(info: &MapInfo, map: &Raster, correction: Pose) -> Result<(MapInfo, Raster)> {
    let res = info.resolution;
    let [ox, oy] = transform([info.origin[0], info.origin[1]], correction);
    let yaw = angle(info.origin[2] + correction[2]);
    let (right, top) = (map.width as f64 * res, map.height as f64 * res);
    let corners = [[0.0, 0.0], [right, 0.0], [0.0, top], [right, top]]
        .map(|corner| transform(corner, [ox, oy, yaw]));
    let extreme = |pick: fn(f64, f64) -> f64, axis: usize| {
        let values = corners.iter().map(|corner| corner[axis]);
        values.reduce(pick).unwrap_or(0.0)
    };
    let low = [0, 1].map(|axis| extreme(f64::min, axis));
    let size = [0, 1].map(|axis| {
        let length = extreme(f64::max, axis) - low[axis];
        (length / res - 1e-9).ceil()
    });
    if size[0] * size[1] > 100_000_000.0 {
        return Err(Error::invalid("transformed map exceeds 100 million cells"));
    }
    let (width, height) = (size[0] as usize, size[1] as usize);
    let mut out = Raster::filled(width, height, UNKNOWN);
    let (s, c) = (yaw.sin(), yaw.cos());
    for (i, pixel) in out.pixels.iter_mut().enumerate() {
        let (row, column) = (i / width, i % width);
        let x = low[0] + (column as f64 + 0.5) * res - ox;
        let y = low[1] + ((height - row) as f64 - 0.5) * res - oy;
        let ix = ((c * x + s * y) / res).floor();
        let iy = ((-s * x + c * y) / res).floor();
        if ix >= 0.0 && ix < map.width as f64 && iy >= 0.0 && iy < map.height as f64 {
            *pixel = map.at(map.height - 1 - iy as usize, ix as usize);
        }
    }
    Ok((info.with("field.pgm", [low[0], low[1], 0.0]), out))
}

#[cfg(test)]
mod tests {
    use std::f64::consts::{FRAC_PI_2, PI};

    use super::*;
    use crate::operator::field::registration;
    use crate::operator::testing::{assert_near, unit_map, TempDir};

    fn raster(rows: &[&[u8]]) -> Raster {
        Raster {
            width: rows[0].len(),
            height: rows.len(),
            pixels: rows.concat(),
        }
    }

    #[test]
    fn rotated_raster_preserves_cell_locations() {
        let map = raster(&[&[0, 254, 205], &[254, 0, 254]]);
        for yaw in [0.0, FRAC_PI_2, PI, -FRAC_PI_2] {
            let (info, out) = rotate_grid(&unit_map(), &map, [4.0, -3.0, yaw]).unwrap();
            assert_eq!(info.origin[2], 0.0);
            assert_eq!(out.pixels.len(), map.pixels.len());
            for row in 0..2 {
                for column in 0..3 {
                    let cell = [column as f64 + 0.5, 2.0 - row as f64 - 0.5];
                    let [x, y] = transform(cell, [4.0, -3.0, yaw]);
                    let to_column = (x - info.origin[0]).floor() as usize;
                    let to_row = out.height - 1 - (y - info.origin[1]).floor() as usize;
                    assert_eq!(out.at(to_row, to_column), map.at(row, column));
                }
            }
        }
    }

    #[test]
    fn arbitrary_rotation_unknown_padding_and_source_yaw() {
        let info = MapInfo {
            origin: [2.0, -1.0, 0.2],
            ..unit_map()
        };
        let map = Raster::filled(30, 20, FREE);
        let (info, out) = rotate_grid(&info, &map, [3.0, 4.0, 0.4]).unwrap();
        assert_eq!(info.origin[2], 0.0);
        let free = out.pixels.iter().filter(|&&p| p == FREE).count();
        let unknown = out.pixels.iter().filter(|&&p| p == UNKNOWN).count();
        assert!(unknown > 0 && free + unknown == out.pixels.len());
        assert!(free.abs_diff(600) <= 4, "{free}");
    }

    #[test]
    fn registration_places_known_wall_pixels() {
        let info = MapInfo::new("map.pgm", 0.1, [-5.0, -1.0, 0.0]);
        let mut map = Raster::filled(30, 20, FREE);
        for row in 0..20 {
            map.pixels[row * 30 + 20] = OCCUPIED;
        }
        let (correction, _) = registration([-4.625, 0.0, 0.0], -4.5, 0.2, 0.0, 0.0);
        let (info, out) = rotate_grid(&info, &map, correction).unwrap();
        let wall: Vec<_> = (0..out.pixels.len())
            .filter(|&i| out.pixels[i] == OCCUPIED)
            .map(|i| (i / out.width, i % out.width))
            .collect();
        assert_eq!(wall.len(), 20);
        for (i, (row, column)) in wall.iter().rev().enumerate() {
            let x = info.origin[0] + (*column as f64 + 0.5) * 0.1;
            let y = info.origin[1] + ((out.height - row) as f64 - 0.5) * 0.1;
            assert_near(&[x, y], &[-2.825, -0.75 + i as f64 * 0.1]);
        }
    }

    #[test]
    fn yaml_keeps_the_layout_and_unread_keys() {
        let info = MapInfo::new("map.pgm", 1e-5, [-4.5, 0.0, 0.25]);
        let text = "free_thresh: 0.196\nimage: map.pgm\nmode: trinary\nnegate: 0\n\
                    occupied_thresh: 0.65\norigin:\n- -4.5\n- 0.0\n- 0.25\nresolution: 1.0e-05\n";
        assert_eq!(info.to_yaml(), text);
        assert_eq!(MapInfo::parse(text).unwrap().resolution, 1e-5);
        let extra = MapInfo::parse(&format!("{text}note: 'it''s: odd'\nby: two words\n")).unwrap();
        let moved = extra.with("field.pgm", [1.0, 2.0, 0.0]).to_yaml();
        assert!(
            moved.contains("by: two words\n")
                && moved.contains("note: 'it''s: odd'\n")
                && moved.contains("image: field.pgm\n")
        );
    }

    #[test]
    fn bad_metadata_and_images_are_refused() {
        let text = unit_map().to_yaml();
        for (from, to) in [
            ("resolution: 1.0", "resolution: 0"),
            ("resolution: 1.0", "resolution: .nan"),
            ("negate: 0", "negate: 1"),
            ("trinary", "scale"),
            ("free_thresh: 0.196", "free_thresh: 0.9"),
            ("- 0.0\n", ""),
            ("image: map.pgm\n", ""),
        ] {
            assert!(text.contains(from));
            let info = MapInfo::parse(&text.replacen(from, to, 1));
            assert!(info.and_then(|i| i.image().map(str::len)).is_err(), "{to}");
        }
        let root = TempDir::new("pgm");
        let base = root.0.join("map");
        let map = raster(&[&[1, 2], &[3, 4]]);
        unit_map().write(&map, &base).unwrap();
        assert_eq!(read_map(&base).unwrap().1, map);
        let commented = b"P5 # a comment\n2 2\n255\n\x01\x02\x03\x04";
        assert_eq!(Raster::from_pgm(commented).unwrap(), map);
        for bad in [&b"P5\n2 2\n255\n\x01"[..], b"P2\n1 1\n255\n1", b"P5\n", b""] {
            assert!(Raster::from_pgm(bad).is_none());
        }
    }
}
