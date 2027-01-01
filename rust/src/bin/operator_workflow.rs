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

use std::io::Write;
use std::process::ExitCode;

use signal_hook::consts::SIGINT;
use thornbots_nodes::operator::cli::{parse, Command, Exit};
use thornbots_nodes::operator::error::Error;
use thornbots_nodes::operator::starts::Config;
use thornbots_nodes::operator::workflow::run;

fn main() -> ExitCode {
    let tokens: Vec<_> = std::env::args_os()
        .skip(1)
        .map(|arg| arg.to_string_lossy().into_owned())
        .collect();
    let args = match parse(&tokens) {
        Ok(args) => args,
        Err(Exit::Help(text)) => {
            let _ = std::io::stdout().write_all(text.as_bytes());
            return ExitCode::SUCCESS;
        }
        Err(Exit::Usage(text)) => {
            let _ = std::io::stderr().write_all(text.as_bytes());
            return ExitCode::from(2);
        }
    };
    match run(&args, &Config::from_environment()) {
        Ok(()) => ExitCode::SUCCESS,
        Err(Error::Interrupted) => {
            // So a shell sees a Ctrl-C, not a failure.
            let _ = signal_hook::low_level::emulate_default_handler(SIGINT);
            ExitCode::from(130)
        }
        Err(error) => {
            let verdict = match args.command {
                Command::Localize => "LOCALIZE FAIL",
                _ => "FAILED",
            };
            let _ = writeln!(std::io::stderr(), "{verdict}: {error}");
            ExitCode::FAILURE
        }
    }
}
