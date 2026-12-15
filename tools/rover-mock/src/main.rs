//! The rover without the rover: serves the same page and speaks the same
//! protocol as the firmware will, with a drawn picture in place of the camera
//! and an optional slow link.

mod camera;
mod link;
mod picture;
mod server;

use std::net::TcpListener;
use std::process::ExitCode;
use std::sync::Arc;
use std::time::Duration;

use camera::Camera;
use link::LinkConfig;

const USAGE: &str = "\
Usage: rover-mock [options]
  --listen <address>   address and port [0.0.0.0:8850]
  --fps <n>            captured frames per second, 1 to 60 [25]
  --kbps <n>           limit the video link to n kbit/s
  --delay <ms>         delay every byte by this much, each way [0]
  --signal <dBm>       report a signal around this, -100 to -10; the rover
                       reports one only on a home network [none]";

struct Options {
    listen: String,
    fps: u16,
    signal: Option<i8>,
    link: LinkConfig,
}

fn options(mut args: impl Iterator<Item = String>) -> Result<Options, String> {
    let mut options = Options {
        listen: "0.0.0.0:8850".into(),
        fps: 25,
        signal: None,
        link: LinkConfig {
            bytes_per_second: None,
            delay: Duration::ZERO,
        },
    };
    while let Some(name) = args.next() {
        let value = args.next().ok_or_else(|| format!("{name} needs a value"))?;
        let number = || {
            value
                .parse::<u32>()
                .map_err(|_| format!("{name}: {value} is not a whole number"))
        };
        match name.as_str() {
            "--listen" => options.listen = value,
            "--fps" => {
                options.fps = match number()? {
                    fps @ 1..=60 => fps as u16,
                    _ => return Err("--fps goes from 1 to 60".into()),
                }
            }
            "--kbps" => match number()? {
                0 => return Err("--kbps must be above 0".into()),
                kbps => options.link.bytes_per_second = Some(f64::from(kbps) * 125.0),
            },
            "--delay" => options.link.delay = Duration::from_millis(number()?.into()),
            "--signal" => match value.parse() {
                Ok(dbm @ -100..=-10) => options.signal = Some(dbm),
                _ => return Err("--signal goes from -100 to -10".into()),
            },
            _ => return Err(format!("unknown option {name}")),
        }
    }
    Ok(options)
}

fn main() -> ExitCode {
    if std::env::args().any(|arg| arg == "--help" || arg == "-h") {
        println!("{USAGE}");
        return ExitCode::SUCCESS;
    }
    let options = match options(std::env::args().skip(1)) {
        Ok(options) => options,
        Err(message) => {
            eprintln!("{message}\n{USAGE}");
            return ExitCode::FAILURE;
        }
    };
    let listener = match TcpListener::bind(&options.listen) {
        Ok(listener) => listener,
        Err(err) => {
            eprintln!("{}: {err}", options.listen);
            return ExitCode::FAILURE;
        }
    };
    println!("http://{}", options.listen);

    let camera = Arc::new(Camera::start(options.fps, options.signal));
    for stream in listener.incoming().flatten() {
        let camera = Arc::clone(&camera);
        std::thread::spawn(move || {
            let peer = stream
                .peer_addr()
                .map_or_else(|_| "?".into(), |a| a.to_string());
            if let Err(err) = server::serve(stream, &camera, options.link) {
                println!("{peer}: {err}");
            }
        });
    }
    ExitCode::SUCCESS
}
