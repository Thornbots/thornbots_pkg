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

//! Python's text formats. Sessions, launch arguments and messages keep the form they have had
//! since this tool was Python, so old sessions and scripts still work.

use std::io;

use serde_json::ser::{CompactFormatter, Formatter, PrettyFormatter, Serializer};
use serde_json::Value;

use crate::operator::error::{Error, Result};

/// The shortest text that reads back as `value`, always with a point or an exponent.
pub fn float(value: f64) -> String {
    if !value.is_finite() {
        return format!("{value}").to_lowercase();
    }
    let scientific = format!("{value:e}");
    let (mantissa, exponent) = scientific.split_once('e').unwrap_or((&scientific, "0"));
    let exponent: i32 = exponent.parse().unwrap_or(0);
    if (-4..16).contains(&exponent) {
        let text = value.to_string();
        return if text.contains('.') {
            text
        } else {
            text + ".0"
        };
    }
    let sign = if exponent < 0 { '-' } else { '+' };
    format!("{mantissa}e{sign}{:02}", exponent.abs())
}

pub fn parse_float(text: &str) -> Option<f64> {
    plain_number(text)?.parse().ok()
}

pub fn parse_int(text: &str) -> Option<i64> {
    let text = plain_number(text)?;
    let digits = text.strip_prefix(['+', '-']).unwrap_or(&text);
    if digits.is_empty() || !digits.bytes().all(|b| b.is_ascii_digit()) {
        return None;
    }
    let limit = if text.starts_with('-') {
        i64::MIN
    } else {
        i64::MAX
    };
    Some(text.parse().unwrap_or(limit))
}

/// Without the surrounding space and the underscores between digits that Python allows.
fn plain_number(text: &str) -> Option<String> {
    let text = text.trim();
    let bytes = text.as_bytes();
    let digit = |i: Option<usize>| i.and_then(|i| bytes.get(i)).is_some_and(u8::is_ascii_digit);
    let misplaced = |i: usize| bytes[i] == b'_' && !(digit(i.checked_sub(1)) && digit(Some(i + 1)));
    if (0..bytes.len()).any(misplaced) {
        return None;
    }
    Some(text.replace('_', ""))
}

/// `repr` of a string.
pub fn quoted(text: &str) -> String {
    let quote = if text.contains('\'') && !text.contains('"') {
        '"'
    } else {
        '\''
    };
    let mut out = String::from(quote);
    for c in text.chars() {
        match c {
            '\\' => out.push_str("\\\\"),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            c if c == quote => out.extend(['\\', c]),
            c if c.is_control() => out.push_str(&format!("\\x{:02x}", u32::from(c))),
            c => out.push(c),
        }
    }
    out.push(quote);
    out
}

/// `repr` of what `json.loads` returns.
pub fn repr(value: &Value) -> String {
    match value {
        Value::Null => "None".into(),
        Value::Bool(true) => "True".into(),
        Value::Bool(false) => "False".into(),
        Value::Number(number) => match number.as_f64() {
            Some(value) if number.is_f64() => float(value),
            _ => number.to_string(),
        },
        Value::String(text) => quoted(text),
        Value::Array(items) => {
            let items: Vec<_> = items.iter().map(repr).collect();
            format!("[{}]", items.join(", "))
        }
        Value::Object(map) => {
            let items: Vec<_> = map
                .iter()
                .map(|(key, value)| format!("{}: {}", quoted(key), repr(value)))
                .collect();
            format!("{{{}}}", items.join(", "))
        }
    }
}

pub fn repr_floats(values: &[f64]) -> String {
    repr(&Value::from(values.to_vec()))
}

/// `json.dumps(value, indent=2)`
pub fn json_pretty(value: &Value) -> String {
    json(value, PrettyFormatter::new())
}

/// `json.dumps(value)`
pub fn json_line(value: &Value) -> String {
    json(value, Spaced(CompactFormatter))
}

fn json(value: &Value, formatter: impl Formatter) -> String {
    let mut out = Vec::new();
    let mut serializer = Serializer::with_formatter(&mut out, Python(formatter));
    // Writing a Value to memory cannot fail.
    let _ = serde::Serialize::serialize(value, &mut serializer);
    String::from_utf8_lossy(&out).into_owned()
}

/// Spaces after commas and colons.
struct Spaced(CompactFormatter);

impl Formatter for Spaced {
    fn begin_array_value<W: ?Sized + io::Write>(
        &mut self,
        writer: &mut W,
        first: bool,
    ) -> io::Result<()> {
        writer.write_all(if first { b"" } else { b", " })
    }

    fn begin_object_key<W: ?Sized + io::Write>(
        &mut self,
        writer: &mut W,
        first: bool,
    ) -> io::Result<()> {
        writer.write_all(if first { b"" } else { b", " })
    }

    fn begin_object_value<W: ?Sized + io::Write>(&mut self, writer: &mut W) -> io::Result<()> {
        writer.write_all(b": ")
    }
}

/// Python's floats and ASCII-only strings, in another formatter's layout.
struct Python<F>(F);

macro_rules! forward {
    ($($name:ident($($arg:ident: $kind:ty),*);)*) => {
        $(fn $name<W: ?Sized + io::Write>(&mut self, writer: &mut W $(, $arg: $kind)*) -> io::Result<()> {
            self.0.$name(writer $(, $arg)*)
        })*
    };
}

impl<F: Formatter> Formatter for Python<F> {
    forward! {
        begin_array();
        end_array();
        begin_array_value(first: bool);
        end_array_value();
        begin_object();
        end_object();
        begin_object_key(first: bool);
        end_object_key();
        begin_object_value();
        end_object_value();
    }

    fn write_f64<W: ?Sized + io::Write>(&mut self, writer: &mut W, value: f64) -> io::Result<()> {
        writer.write_all(float(value).as_bytes())
    }

    fn write_string_fragment<W: ?Sized + io::Write>(
        &mut self,
        writer: &mut W,
        fragment: &str,
    ) -> io::Result<()> {
        for c in fragment.chars() {
            if c.is_ascii() && c != '\x7f' {
                writer.write_all(&[c as u8])?;
            } else if c == '\x7f' {
                writer.write_all(b"\x7f")?;
            } else {
                for unit in c.encode_utf16(&mut [0; 2]) {
                    write!(writer, "\\u{unit:04x}")?;
                }
            }
        }
        Ok(())
    }
}

/// `shlex.split`
pub fn split_shell(text: &str, comments: bool) -> Result<Vec<String>> {
    let mut words = Vec::new();
    let mut word: Option<String> = None;
    let mut chars = text.chars();
    while let Some(c) = chars.next() {
        match c {
            ' ' | '\t' | '\r' | '\n' => words.extend(word.take()),
            '#' if comments => {
                words.extend(word.take());
                chars.by_ref().find(|&c| c == '\n');
            }
            '\\' => {
                let next = chars
                    .next()
                    .ok_or_else(|| Error::invalid("No escaped character"))?;
                word.get_or_insert_default().push(next);
            }
            '\'' | '"' => quote(c, &mut chars, word.get_or_insert_default())?,
            c => word.get_or_insert_default().push(c),
        }
    }
    words.extend(word);
    Ok(words)
}

/// Reads up to the closing `quote`.
fn quote(quote: char, chars: &mut std::str::Chars, word: &mut String) -> Result {
    let unclosed = || Error::invalid("No closing quotation");
    loop {
        match chars.next().ok_or_else(unclosed)? {
            c if c == quote => return Ok(()),
            '\\' if quote == '"' => {
                let next = chars
                    .next()
                    .ok_or_else(|| Error::invalid("No escaped character"))?;
                if next != '"' && next != '\\' {
                    word.push('\\');
                }
                word.push(next);
            }
            c => word.push(c),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    #[test]
    fn floats_read_as_python_writes_them() {
        for (value, text) in [
            (0.0, "0.0"),
            (-0.0, "-0.0"),
            (4.0, "4.0"),
            (-3.53, "-3.53"),
            (1e-5, "1e-05"),
            (1.5e-7, "1.5e-07"),
            (0.0001, "0.0001"),
            (1e15, "1000000000000000.0"),
            (1e16, "1e+16"),
            (1.25e120, "1.25e+120"),
            (f64::from(0.05f32), "0.05000000074505806"),
            (f64::INFINITY, "inf"),
            (f64::NAN, "nan"),
        ] {
            assert_eq!(float(value), text);
        }
    }

    #[test]
    fn numbers_are_read_as_python_reads_them() {
        assert_eq!(parse_float(" 1_0.5 "), Some(10.5));
        assert_eq!(parse_float("-.5e1"), Some(-5.0));
        assert!(parse_float("NaN").unwrap().is_nan());
        assert_eq!(parse_int("+1_000"), Some(1000));
        for bad in ["", "oops", "_1", "1_", "1__0", "0x1", "1 0"] {
            assert!(parse_float(bad).is_none(), "{bad}");
        }
        assert!(parse_int("1.0").is_none());
    }

    #[test]
    fn json_keeps_integers_order_and_layout() {
        let value = json!({"b": [2, 2.0], "a": null, "é": true, "empty": []});
        assert_eq!(
            json_line(&value),
            r#"{"b": [2, 2.0], "a": null, "\u00e9": true, "empty": []}"#
        );
        assert_eq!(
            json_pretty(&json!({"b": [2, 1e-5], "e": []})),
            "{\n  \"b\": [\n    2,\n    1e-05\n  ],\n  \"e\": []\n}"
        );
        assert_eq!(
            repr(&json!({"a": [1, 2.0], "t": null, "it's": "x"})),
            r#"{'a': [1, 2.0], 't': None, "it's": 'x'}"#
        );
    }

    #[test]
    fn words_are_split_as_shlex_does() {
        let split = |text| split_shell(text, true).unwrap();
        assert_eq!(split(r#""a:=1 b:=2" # c"#), ["a:=1 b:=2"]);
        assert_eq!(
            split(r#"a\ b 'c"d' "" "x\"\y""#),
            ["a b", "c\"d", "", "x\"\\y"]
        );
        assert_eq!(split("a#b c\nd"), ["a", "d"]);
        assert_eq!(split_shell("a#b", false).unwrap(), ["a#b"]);
        assert!(split_shell("'a", false).is_err());
        assert!(split_shell("a\\", false).is_err());
    }
}
