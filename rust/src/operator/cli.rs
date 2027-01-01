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

//! The command line, read the way argparse reads it: options and arguments in any order, options
//! shortened while unambiguous, and `name:=value` launch arguments anywhere.

use std::collections::HashMap;

use crate::operator::python;
use crate::operator::starts::Team;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Command {
    Mapping,
    Save,
    BootPose,
    Preflight,
    Align,
    PrepareRoom,
    Check,
    Pause,
    Resume,
    Localize,
    Convergence,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Kind {
    Flag,
    Float,
    Int,
    Team,
}

type Options = &'static [(&'static str, Kind)];

struct Spec {
    command: Command,
    name: &'static str,
    /// The name of its one argument.
    argument: Option<&'static str>,
    launch_args: bool,
    options: Options,
    help: &'static str,
}

const WAIT: Options = &[
    ("--sim-time", Kind::Flag),
    ("--timeout", Kind::Float),
    ("--max-age", Kind::Float),
];

macro_rules! spec {
    ($command:ident, $name:literal, $argument:expr, $launch_args:literal, $options:expr) => {
        Spec {
            command: Command::$command,
            name: $name,
            argument: $argument,
            launch_args: $launch_args,
            options: $options,
            help: include_str!(concat!("help/", $name, ".txt")),
        }
    };
}

const MAIN_HELP: &str = include_str!("help/main.txt");

static COMMANDS: [Spec; 11] = [
    spec!(
        Mapping,
        "mapping",
        Some("session"),
        true,
        &[
            ("--room", Kind::Flag),
            ("--raw-odom", Kind::Flag),
            ("--rf2o", Kind::Flag),
            ("--no-referee", Kind::Flag),
            ("--team", Kind::Team),
            WAIT[0],
            WAIT[1],
            WAIT[2],
        ]
    ),
    spec!(Save, "save", Some("output"), false, WAIT),
    spec!(BootPose, "boot-pose", Some("output"), false, WAIT),
    spec!(Preflight, "preflight", None, false, WAIT),
    spec!(
        Align,
        "align",
        Some("source"),
        true,
        &[
            ("--team", Kind::Team),
            ("--x", Kind::Float),
            ("--y", Kind::Float),
            ("--yaw", Kind::Float),
        ]
    ),
    spec!(PrepareRoom, "prepare-room", Some("source"), false, &[]),
    spec!(Check, "check", Some("directory"), false, &[]),
    spec!(Pause, "pause", Some("session"), false, WAIT),
    spec!(Resume, "resume", Some("session"), false, WAIT),
    spec!(
        Localize,
        "localize",
        Some("directory"),
        true,
        &[
            ("--raw-odom", Kind::Flag),
            ("--rf2o", Kind::Flag),
            ("--no-referee", Kind::Flag),
            ("--team", Kind::Team),
            WAIT[0],
            WAIT[1],
            WAIT[2],
        ]
    ),
    spec!(
        Convergence,
        "convergence",
        Some("directory"),
        true,
        &[
            ("--max-std", Kind::Float),
            ("--max-yaw-std", Kind::Float),
            ("--max-distance", Kind::Float),
            ("--max-yaw", Kind::Float),
            ("--hold", Kind::Float),
            ("--samples", Kind::Int),
            WAIT[0],
            WAIT[1],
            WAIT[2],
        ]
    ),
];

/// What AMCL must show before its pose counts as converged.
#[derive(Clone, Debug, PartialEq)]
pub struct Gates {
    /// m
    pub max_std: f64,
    /// rad
    pub max_yaw_std: f64,
    /// m from the registered root
    pub max_distance: f64,
    /// rad from the registered root
    pub max_yaw: f64,
    /// s
    pub hold: f64,
    pub samples: i64,
}

impl Default for Gates {
    fn default() -> Self {
        Self {
            max_std: 0.25,
            max_yaw_std: 0.15,
            max_distance: 0.4,
            max_yaw: 0.25,
            hold: 5.0,
            samples: 5,
        }
    }
}

/// s; what `localize` and `convergence` allow.
pub const CONVERGENCE_MAX_AGE: f64 = 3.0;

#[derive(Clone, Debug, PartialEq)]
pub struct Args {
    pub command: Command,
    /// The session directory, as given.
    pub session: Option<String>,
    pub launch_args: Vec<String>,
    pub room: bool,
    pub rf2o: bool,
    pub no_referee: bool,
    pub team: Option<Team>,
    pub x: Option<f64>,
    pub y: Option<f64>,
    pub yaw: f64,
    pub gates: Gates,
    pub sim_time: bool,
    /// s
    pub timeout: f64,
    /// s
    pub max_age: f64,
}

/// Why there is nothing to run.
#[derive(Clone, Debug, PartialEq)]
pub enum Exit {
    /// Goes to stdout, with status 0.
    Help(String),
    /// Goes to stderr, with status 2.
    Usage(String),
}

fn usage_error(help: &str, program: &str, message: &str) -> Exit {
    let usage = help.split("\n\n").next().unwrap_or(help).trim_end();
    Exit::Usage(format!("{usage}\n{program}: error: {message}\n"))
}

const PROGRAM: &str = "operator_workflow";

impl Spec {
    fn error(&self, message: &str) -> Exit {
        usage_error(self.help, &format!("{PROGRAM} {}", self.name), message)
    }

    fn option_error(&self, option: &str, message: &str) -> Exit {
        self.error(&format!("argument {option}: {message}"))
    }
}

fn main_error(message: &str) -> Exit {
    usage_error(MAIN_HELP, PROGRAM, message)
}

#[derive(Clone, Debug)]
enum Token {
    /// The first `--`.
    Separator,
    Argument,
    /// An option by its full name, with what followed `=`.
    Option(&'static str, Option<String>),
    Unknown,
}

const HELP: [&str; 2] = ["-h", "--help"];

/// -5, -.5 and -1.5, but not -1e5
fn is_negative_number(text: &str) -> bool {
    let Some(text) = text.strip_prefix('-') else {
        return false;
    };
    let digits = |text: &str| text.bytes().all(|b| b.is_ascii_digit());
    match text.split_once('.') {
        Some((whole, fraction)) => digits(whole) && digits(fraction) && !fraction.is_empty(),
        None => digits(text) && !text.is_empty(),
    }
}

/// Err carries an ambiguous option's message.
fn classify(text: &str, options: Options) -> Result<Token, String> {
    if !text.starts_with('-') || text.len() == 1 {
        return Ok(Token::Argument);
    }
    let names = || {
        HELP.into_iter()
            .chain(options.iter().map(|(name, _)| *name))
    };
    if let Some(name) = names().find(|name| *name == text) {
        return Ok(Token::Option(name, None));
    }
    let (name, value) = match text.split_once('=') {
        Some((name, value)) => (name, Some(value.to_string())),
        None => (text, None),
    };
    if let Some(name) = names().find(|n| *n == name) {
        return Ok(Token::Option(name, value));
    }
    if text.starts_with("--") {
        let matches: Vec<_> = names().filter(|n| n.starts_with(name)).collect();
        match matches[..] {
            [] => {}
            [name] => return Ok(Token::Option(name, value)),
            _ => {
                let matches = matches.join(", ");
                return Err(format!("ambiguous option: {text} could match {matches}"));
            }
        }
    } else if let Some(rest) = text.strip_prefix("-h") {
        // -hx is -h followed by an unknown -x.
        let value = rest.starts_with('-').then(|| rest.to_string());
        return Ok(Token::Option("-h", value));
    }
    if is_negative_number(text) || text.contains(' ') {
        return Ok(Token::Argument);
    }
    Ok(Token::Unknown)
}

fn classify_all(tokens: &[String], options: Options) -> Result<Vec<Token>, String> {
    let mut kinds = Vec::new();
    for text in tokens {
        let separated = kinds.iter().any(|kind| matches!(kind, Token::Separator));
        kinds.push(match text.as_str() {
            _ if separated => Token::Argument,
            "--" => Token::Separator,
            text => classify(text, options)?,
        });
    }
    Ok(kinds)
}

#[derive(Default)]
struct Values {
    session: Option<String>,
    launch_args: Option<Vec<String>>,
    flags: Vec<&'static str>,
    floats: HashMap<&'static str, f64>,
    samples: Option<i64>,
    team: Option<Team>,
}

struct Parser<'a> {
    spec: &'static Spec,
    tokens: &'a [String],
    kinds: Vec<Token>,
    values: Values,
    extras: Vec<String>,
}

impl Parser<'_> {
    /// Takes the arguments from `start`, as many as are still wanted. Returns where it stopped.
    fn take_arguments(&mut self, start: usize) -> usize {
        let run = |from: usize, separators_only: bool| {
            let rest = self.kinds[from..].iter();
            let taken = rest.take_while(|kind| match kind {
                Token::Separator => true,
                Token::Argument => !separators_only,
                _ => false,
            });
            from + taken.count()
        };
        // The first `--` of each group is punctuation, not a value.
        let values = |from: usize, to: usize| {
            let mut values = self.tokens[from..to].to_vec();
            if let Some(i) = values.iter().position(|value| value == "--") {
                values.remove(i);
            }
            values
        };
        let mut at = start;
        if self.spec.argument.is_some() && self.values.session.is_none() {
            let first = run(at, true);
            if !matches!(self.kinds.get(first), Some(Token::Argument)) {
                return start;
            }
            let end = run(first + 1, true);
            self.values.session = values(at, end).into_iter().next();
            at = end;
        }
        if self.spec.launch_args && self.values.launch_args.is_none() {
            let end = run(at, false);
            self.values.launch_args = Some(values(at, end));
            at = end;
        }
        at
    }

    /// Takes the option at `at`. Returns where the next token is.
    fn take_option(&mut self, at: usize) -> Result<usize, Exit> {
        let Token::Option(name, value) = self.kinds[at].clone() else {
            self.extras.push(self.tokens[at].clone());
            return Ok(at + 1);
        };
        let spec = self.spec;
        let kind = spec.options.iter().find(|(option, _)| *option == name);
        let kind = kind.map_or(Kind::Flag, |(_, kind)| *kind);
        let shown = if HELP.contains(&name) {
            "-h/--help"
        } else {
            name
        };
        if kind == Kind::Flag {
            if let Some(value) = value {
                let value = python::quoted(&value);
                let message = format!("ignored explicit argument {value}");
                return Err(spec.option_error(shown, &message));
            }
            if HELP.contains(&name) {
                return Err(Exit::Help(spec.help.into()));
            }
            self.values.flags.push(name);
            for (one, other) in [("--raw-odom", "--rf2o"), ("--rf2o", "--raw-odom")] {
                if name == one && self.values.flags.contains(&other) {
                    let message = format!("not allowed with argument {other}");
                    return Err(spec.option_error(name, &message));
                }
            }
            return Ok(at + 1);
        }
        let (value, next) = match (value, self.kinds.get(at + 1)) {
            (Some(value), _) => (value, at + 1),
            (None, Some(Token::Argument)) => (self.tokens[at + 1].clone(), at + 2),
            _ => return Err(spec.option_error(name, "expected one argument")),
        };
        self.store(name, kind, &value)?;
        Ok(next)
    }

    fn store(&mut self, name: &'static str, kind: Kind, value: &str) -> Result<(), Exit> {
        let invalid = |what: &str| {
            let message = format!("invalid {what}: {}", python::quoted(value));
            self.spec.option_error(name, &message)
        };
        match kind {
            Kind::Flag => {}
            Kind::Float => {
                let value = python::parse_float(value).ok_or_else(|| invalid("float value"))?;
                self.values.floats.insert(name, value);
            }
            Kind::Int => {
                let value = python::parse_int(value).ok_or_else(|| invalid("int value"))?;
                self.values.samples = Some(value);
            }
            Kind::Team => {
                let team = Team::parse(value).ok_or_else(|| {
                    let message = format!(
                        "invalid choice: {} (choose from 'red', 'blue')",
                        python::quoted(value)
                    );
                    self.spec.option_error(name, &message)
                })?;
                self.values.team = Some(team);
            }
        }
        Ok(())
    }

    fn run(&mut self) -> Result<(), Exit> {
        let is_option = |kind: &Token| matches!(kind, Token::Option(..) | Token::Unknown);
        let mut at = 0;
        while let Some(next) = self.kinds[at..].iter().position(is_option) {
            let next = at + next;
            if at != next {
                let end = self.take_arguments(at);
                if end > at {
                    at = end;
                    continue;
                }
            }
            self.extras.extend_from_slice(&self.tokens[at..next]);
            at = self.take_option(next)?;
        }
        let end = self.take_arguments(at);
        self.extras.extend_from_slice(&self.tokens[end..]);

        let mut missing = Vec::new();
        if self.values.session.is_none() {
            missing.extend(self.spec.argument);
        }
        if self.spec.launch_args && self.values.launch_args.is_none() {
            missing.push("launch_args");
        }
        if self.spec.command == Command::Align && !self.values.floats.contains_key("--yaw") {
            missing.push("--yaw");
        }
        if !missing.is_empty() {
            let message = format!(
                "the following arguments are required: {}",
                missing.join(", ")
            );
            return Err(self.spec.error(&message));
        }
        Ok(())
    }
}

/// argparse takes -2e-05 for an option, so it is joined to the option before it.
fn join_scientific(tokens: &[String]) -> Vec<String> {
    let scientific = |text: &str| {
        let Some((mantissa, exponent)) = text
            .strip_prefix('-')
            .and_then(|text| text.split_once(['e', 'E']))
        else {
            return false;
        };
        let exponent = exponent.strip_prefix(['+', '-']).unwrap_or(exponent);
        let digits = |text: &str| text.bytes().all(|b| b.is_ascii_digit());
        let (whole, fraction) = mantissa.split_once('.').unwrap_or(("", mantissa));
        digits(whole)
            && digits(fraction)
            && !fraction.is_empty()
            && digits(exponent)
            && !exponent.is_empty()
    };
    let mut joined: Vec<String> = Vec::new();
    // From the end, as an option's value may itself look like an option.
    for token in tokens.iter().rev() {
        let takes_value = ["--x", "--y", "--yaw"].contains(&token.as_str());
        match joined.last_mut() {
            Some(next) if takes_value && scientific(next) => *next = format!("{token}={next}"),
            _ => joined.push(token.clone()),
        }
    }
    joined.reverse();
    joined
}

/// `tokens` without the program's name.
pub fn parse(tokens: &[String]) -> Result<Args, Exit> {
    let tokens = join_scientific(tokens);
    let kinds = classify_all(&tokens, &[]).map_err(|message| main_error(&message))?;
    let mut extras = Vec::new();
    let mut start = None;
    for (i, kind) in kinds.iter().enumerate() {
        match kind {
            Token::Option(_, Some(value)) => {
                let value = python::quoted(value);
                return Err(main_error(&format!(
                    "argument -h/--help: ignored explicit argument {value}"
                )));
            }
            Token::Option(_, None) => return Err(Exit::Help(MAIN_HELP.into())),
            Token::Unknown => extras.push(tokens[i].clone()),
            Token::Separator | Token::Argument => {
                let has_command = !matches!(kind, Token::Separator)
                    || matches!(kinds.get(i + 1), Some(Token::Argument));
                start = has_command.then_some(i);
                break;
            }
        }
    }
    let Some(start) = start else {
        return Err(main_error("the following arguments are required: command"));
    };
    let name = tokens[start].as_str();
    let Some(spec) = COMMANDS.iter().find(|spec| spec.name == name) else {
        let names: Vec<_> = COMMANDS.iter().map(|s| python::quoted(s.name)).collect();
        return Err(main_error(&format!(
            "argument command: invalid choice: {} (choose from {})",
            python::quoted(name),
            names.join(", ")
        )));
    };
    let tokens = &tokens[start + 1..];
    let mut parser = Parser {
        spec,
        tokens,
        kinds: classify_all(tokens, spec.options).map_err(|message| spec.error(&message))?,
        values: Values::default(),
        extras,
    };
    parser.run()?;
    let Parser { values, extras, .. } = parser;
    finish(spec, values, extras)
}

fn finish(spec: &Spec, values: Values, extras: Vec<String>) -> Result<Args, Exit> {
    let mut launch_args = values.launch_args.unwrap_or_default();
    let launchable = |arg: &String| arg.contains(":=") && !arg.contains("  ");
    if !spec.launch_args && !extras.is_empty() || !extras.iter().all(launchable) {
        return Err(main_error(&format!(
            "unrecognized arguments: {}",
            extras.join(" ")
        )));
    }
    launch_args.extend(extras);

    let in_order = |names: &[&'static str], bad: fn(f64) -> bool| {
        names
            .iter()
            .find(|name| values.floats.get(*name).is_some_and(|value| bad(*value)))
            .map(|name| name[2..].replace('-', "_"))
    };
    let declared: Vec<_> = spec.options.iter().map(|(name, _)| *name).collect();
    if let Some(name) = in_order(&declared, |value| !value.is_finite()) {
        return Err(main_error(&format!("{name} must be finite")));
    }
    let positive = [
        "--timeout",
        "--max-age",
        "--max-std",
        "--max-yaw-std",
        "--max-distance",
        "--max-yaw",
        "--hold",
    ];
    let bad = in_order(&positive, |value| value <= 0.0)
        .or_else(|| (values.samples? <= 0).then(|| "samples".into()));
    if let Some(name) = bad {
        return Err(main_error(&format!("{name} must be positive")));
    }

    let flag = |name| values.flags.contains(&name);
    let given = |name| values.floats.get(name).copied();
    let standard = Gates::default();
    Ok(Args {
        command: spec.command,
        session: values.session,
        launch_args,
        room: flag("--room"),
        rf2o: flag("--rf2o"),
        no_referee: flag("--no-referee"),
        team: values.team,
        x: given("--x"),
        y: given("--y"),
        yaw: given("--yaw").unwrap_or_default(),
        gates: Gates {
            max_std: given("--max-std").unwrap_or(standard.max_std),
            max_yaw_std: given("--max-yaw-std").unwrap_or(standard.max_yaw_std),
            max_distance: given("--max-distance").unwrap_or(standard.max_distance),
            max_yaw: given("--max-yaw").unwrap_or(standard.max_yaw),
            hold: given("--hold").unwrap_or(standard.hold),
            samples: values.samples.unwrap_or(standard.samples),
        },
        sim_time: flag("--sim-time"),
        timeout: given("--timeout").unwrap_or(60.0),
        max_age: given("--max-age").unwrap_or(match spec.command {
            Command::Convergence => CONVERGENCE_MAX_AGE,
            _ => 30.0,
        }),
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn parse_line(line: &str) -> Result<Args, Exit> {
        let tokens: Vec<_> = line.split_whitespace().map(str::to_string).collect();
        parse(&tokens)
    }

    fn message(line: &str) -> String {
        match parse_line(line) {
            Err(Exit::Usage(text)) => text.lines().last().unwrap().to_string(),
            other => panic!("{line}: {other:?}"),
        }
    }

    #[test]
    fn launch_arguments_may_stand_anywhere() {
        let args = parse_line("mapping --room S a:=1 --sim-time b:=-2 --max-age 4").unwrap();
        assert_eq!(args.session.as_deref(), Some("S"));
        assert_eq!(args.launch_args, ["a:=1", "b:=-2"]);
        assert!(args.room && args.sim_time && !args.rf2o);
        assert_eq!((args.timeout, args.max_age), (60.0, 4.0));
        assert_eq!(parse_line("convergence S").unwrap().max_age, 3.0);
    }

    #[test]
    fn negative_scientific_yaw_parses() {
        let args = parse_line("align S --x -3.53 --y -0.426 --yaw -2e-05").unwrap();
        assert_eq!(
            (args.x, args.y, args.yaw),
            (Some(-3.53), Some(-0.426), -2e-5)
        );
    }

    #[test]
    fn operator_seed_removed() {
        for option in ["--odom-x", "--odom-y"] {
            assert_eq!(
                message(&format!("mapping SESSION {option} 99")),
                format!("operator_workflow: error: unrecognized arguments: {option} 99")
            );
        }
    }

    #[test]
    fn mistakes_name_the_command_and_option() {
        for (line, expected) in [
            ("", ": error: the following arguments are required: command"),
            ("fly", ": error: argument command: invalid choice: 'fly' (choose from 'mapping', 'save', 'boot-pose', 'preflight', 'align', 'prepare-room', 'check', 'pause', 'resume', 'localize', 'convergence')"),
            ("align S", " align: error: the following arguments are required: --yaw"),
            ("save", " save: error: the following arguments are required: output"),
            ("mapping S --raw-odom --rf2o", " mapping: error: argument --rf2o: not allowed with argument --raw-odom"),
            ("mapping S --team green", " mapping: error: argument --team: invalid choice: 'green' (choose from 'red', 'blue')"),
            ("mapping S --t red", " mapping: error: ambiguous option: --t could match --team, --timeout"),
            ("convergence S --samples 1.5", " convergence: error: argument --samples: invalid int value: '1.5'"),
            ("pause S --timeout", " pause: error: argument --timeout: expected one argument"),
            ("pause S --sim-time=1", " pause: error: argument --sim-time: ignored explicit argument '1'"),
            ("check S extra", ": error: unrecognized arguments: extra"),
            ("align S --yaw nan", ": error: yaw must be finite"),
            ("save S --timeout 0", ": error: timeout must be positive"),
        ] {
            assert_eq!(message(line), format!("operator_workflow{expected}"));
        }
    }

    #[test]
    fn help_is_printed_for_the_command() {
        assert_eq!(parse_line("-h"), Err(Exit::Help(MAIN_HELP.into())));
        let Err(Exit::Help(text)) = parse_line("localize --he") else {
            panic!()
        };
        assert!(text.starts_with("usage: operator_workflow localize [-h]"));
    }
}
