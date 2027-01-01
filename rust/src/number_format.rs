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

//! C's `%.Nf` and `%.Ng`, which the evidence files and their readers were written against.

fn non_finite(value: f64) -> Option<String> {
    let sign = if value.is_sign_negative() { "-" } else { "" };
    if value.is_nan() {
        Some(format!("{sign}nan"))
    } else if value.is_infinite() {
        Some(format!("{sign}inf"))
    } else {
        None
    }
}

/// `%.{precision}f`
pub fn fixed(value: f64, precision: usize) -> String {
    non_finite(value).unwrap_or_else(|| format!("{value:.precision$}"))
}

/// `%.{digits}g`
pub fn general(value: f64, digits: usize) -> String {
    if let Some(text) = non_finite(value) {
        return text;
    }
    let digits = digits.max(1);
    let scientific = format!("{value:.*e}", digits - 1);
    let (mantissa, exponent) = scientific.split_once('e').unwrap_or((&scientific, "0"));
    let exponent: i32 = exponent.parse().unwrap_or(0);
    if exponent < -4 || exponent >= digits as i32 {
        let sign = if exponent < 0 { '-' } else { '+' };
        return format!("{}e{sign}{:02}", trim(mantissa), exponent.unsigned_abs());
    }
    let decimals = (digits as i32 - 1 - exponent) as usize;
    trim(&format!("{value:.decimals$}")).into()
}

fn trim(number: &str) -> &str {
    if number.contains('.') {
        number.trim_end_matches('0').trim_end_matches('.')
    } else {
        number
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn matches_printf() {
        for (value, digits, expected) in [
            (0.0, 6, "0"),
            (-0.0, 6, "-0"),
            (30.0, 6, "30"),
            (2.5, 6, "2.5"),
            (1234567.0, 6, "1.23457e+06"),
            (999999.5, 6, "1e+06"),
            (0.0001, 6, "0.0001"),
            (0.00001, 6, "1e-05"),
            (0.1, 17, "0.10000000000000001"),
            (360.0, 17, "360"),
            (1e300, 17, "1.0000000000000001e+300"),
            (f64::INFINITY, 6, "inf"),
            (-f64::NAN, 6, "-nan"),
        ] {
            assert_eq!(general(value, digits), expected);
        }
        assert_eq!(fixed(0.0625, 3), "0.062");
        assert_eq!(fixed(2.5, 0), "2");
        assert_eq!(fixed(-0.0001, 3), "-0.000");
        assert_eq!(fixed(f64::NEG_INFINITY, 3), "-inf");
    }
}
