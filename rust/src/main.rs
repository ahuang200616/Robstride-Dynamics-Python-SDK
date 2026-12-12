//! Interactive arm controller (Rust port of `main.py`).

use std::io::BufRead;
use std::process::ExitCode;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{self, TryRecvError};
use std::sync::Arc;
use std::thread::{self, sleep};
use std::time::{Duration, Instant};

use robstride_rs::arm::{Arm, Timing};
use robstride_rs::bus::{AnyBus, CanBus, SimBus};
use robstride_rs::cli::{self, Command};
use robstride_rs::config;
use robstride_rs::error::{Error, Result};

const LOOP_PERIOD: Duration = Duration::from_millis(40);
const PRINT_PERIOD: Duration = Duration::from_millis(250);
/// An iteration this slow means the control loop is missing its deadline.
const OVERRUN: Duration = Duration::from_millis(100);

const HELP: &str = "\
Usage: robstride-rs --id <ID>... [--can <iface>] [--usb] [--dry-run]
       robstride-rs --all [--can <iface>] [--usb] [--dry-run]
       robstride-rs --list

  --id <ID>...   motor IDs to control (must be listed in src/config.rs)
  --all          control every motor in src/config.rs
  --can <iface>  SocketCAN interface (default: can0)
  --usb          talk to the candleLight adapter directly (needs the `usb` feature)
  --dry-run      simulate the motors; nothing is sent to a real bus
  --list         print the configured motors and exit";

struct Args {
    ids: Vec<u8>,
    all: bool,
    list: bool,
    iface: String,
    usb: bool,
    dry_run: bool,
}

fn parse_args() -> std::result::Result<Args, String> {
    let mut a = Args {
        ids: vec![],
        all: false,
        list: false,
        iface: "can0".into(),
        usb: false,
        dry_run: false,
    };
    let mut it = std::env::args().skip(1).peekable();
    while let Some(arg) = it.next() {
        match arg.as_str() {
            "--id" => {
                while let Some(next) = it.peek() {
                    if next.starts_with("--") {
                        break;
                    }
                    let v = it.next().unwrap();
                    let id: u8 = v.parse().map_err(|_| format!("'{v}' is not a motor ID"))?;
                    if !(1..=127).contains(&id) {
                        return Err(format!("motor ID {id} is out of range (1-127)"));
                    }
                    a.ids.push(id);
                }
            }
            "--all" => a.all = true,
            "--list" => a.list = true,
            "--usb" => a.usb = true,
            "--dry-run" => a.dry_run = true,
            "--can" => a.iface = it.next().ok_or("--can needs an interface name")?,
            "-h" | "--help" => return Err(HELP.to_string()),
            other => return Err(format!("unknown argument '{other}'\n\n{HELP}")),
        }
    }
    Ok(a)
}

fn open_bus(args: &Args, ids: &[u8]) -> Result<AnyBus> {
    if args.dry_run {
        Ok(AnyBus::Sim(SimBus::new(ids)))
    } else if args.usb {
        open_usb()
    } else {
        open_socketcan(&args.iface)
    }
}

#[cfg(feature = "usb")]
fn open_usb() -> Result<AnyBus> {
    Ok(AnyBus::Usb(robstride_rs::bus::GsUsbBus::open()?))
}

#[cfg(not(feature = "usb"))]
fn open_usb() -> Result<AnyBus> {
    Err(Error::Invalid(
        "built without the `usb` feature (cargo build --features usb)".into(),
    ))
}

#[cfg(target_os = "linux")]
fn open_socketcan(iface: &str) -> Result<AnyBus> {
    Ok(AnyBus::SocketCan(robstride_rs::bus::SocketCanBus::open(
        iface,
    )?))
}

#[cfg(not(target_os = "linux"))]
fn open_socketcan(_iface: &str) -> Result<AnyBus> {
    Err(Error::Invalid(
        "SocketCAN is only available on Linux; use --usb".into(),
    ))
}

fn print_motors(arm: &Arm<impl CanBus>) {
    for m in arm.motors() {
        let c = m.config();
        println!(
            "  ID {:>3}  {:<13} {:<9} torque cap {:>5.1} Nm  limits {}..{} deg",
            c.id,
            c.name,
            c.model.name(),
            m.max_torque_nm(),
            c.limit_deg.0,
            c.limit_deg.1
        );
    }
}

/// Returns Ok(false) when the user asked to quit.
fn handle(arm: &mut Arm<impl CanBus>, cmd: Command) -> Result<bool> {
    match cmd {
        Command::Empty => {}
        Command::Quit => return Ok(false),
        Command::Zero(id) => {
            arm.zero(id)?;
            if let Some(t) = arm.motor(id).and_then(|m| m.telemetry()) {
                println!("{t}");
            }
            println!("Permanent zero saved for Motor {id}.");
        }
        Command::Status(Some(id)) => match arm.status(id)? {
            Some(t) => println!("{t}"),
            None => println!("Motor {id}: no telemetry yet."),
        },
        Command::Status(None) => {
            let ids: Vec<u8> = arm.motors().iter().map(|m| m.id()).collect();
            for id in ids {
                if let Some(t) = arm.status(id)? {
                    println!("{t}");
                }
            }
        }
        Command::Speed(id, v) => {
            let s = arm.set_default_speed(id, v)?;
            println!("Motor {id} default speed: {s:.2} rad/s");
        }
        Command::Torque(id, nm) => {
            let applied = arm.set_max_torque(id, nm)?;
            println!("Motor {id} max torque: {applied:.2} Nm");
        }
        Command::Move { id, deg, speed } => arm.set_target(id, deg, speed, None, Instant::now())?,
    }
    Ok(true)
}

fn run(args: Args) -> Result<()> {
    let ids: Vec<u8> = if args.all {
        config::ARM.iter().map(|c| c.id).collect()
    } else {
        args.ids.clone()
    };

    // Fail fast on any ID that is not configured instead of silently skipping it.
    let bus = open_bus(&args, &ids)?;
    let mut arm = Arm::new(bus, Timing::hardware());
    for id in &ids {
        let cfg = config::find(*id).ok_or_else(|| {
            Error::Invalid(format!(
                "motor ID {id} is not in src/config.rs; add it or fix --id"
            ))
        })?;
        arm.add_motor(cfg)?;
    }

    let running = Arc::new(AtomicBool::new(true));
    {
        let r = running.clone();
        ctrlc::set_handler(move || r.store(false, Ordering::SeqCst))
            .map_err(|e| Error::Bus(format!("cannot install signal handler: {e}")))?;
    }

    println!("Enabling motors:");
    print_motors(&arm);
    // Dropping `arm` (also on error) disables every motor.
    arm.init_all()?;
    println!(
        "\nReady. Commands can be entered mid-move.\n{}\n",
        cli::USAGE
    );

    let (tx, rx) = mpsc::channel::<String>();
    thread::spawn(move || {
        for line in std::io::stdin()
            .lock()
            .lines()
            .map_while(std::result::Result::ok)
        {
            if tx.send(line).is_err() {
                break;
            }
        }
    });

    let mut next_tick = Instant::now();
    let mut last_print = Instant::now() - PRINT_PERIOD;
    let mut was_moving = false;
    let mut overruns = 0u32;

    let result = loop {
        if !running.load(Ordering::SeqCst) {
            println!("\nInterrupted by user.");
            break Ok(());
        }
        let tick_start = Instant::now();

        let mut ran_command = false;
        match rx.try_recv() {
            Ok(line) => {
                ran_command = true;
                match cli::parse(&line).and_then(|c| handle(&mut arm, c)) {
                    Ok(true) => {}
                    Ok(false) => break Ok(()),
                    // A bus failure is fatal; bad input or a rejected move is not.
                    Err(e @ (Error::Bus(_) | Error::NoDevice(_))) => break Err(e),
                    Err(e) => println!("Invalid command: {e}"),
                }
            }
            Err(TryRecvError::Empty) => {}
            Err(TryRecvError::Disconnected) => break Ok(()), // stdin closed
        }

        if let Err(e) = arm.update(Instant::now()) {
            break Err(e);
        }
        for event in arm.take_events() {
            println!("\nWARNING: {event}");
        }

        let moving = arm.any_moving();
        if (moving && tick_start.duration_since(last_print) >= PRINT_PERIOD)
            || (was_moving && !moving)
        {
            for m in arm.motors() {
                if let Some(t) = m.telemetry() {
                    println!("{t}");
                }
            }
            last_print = tick_start;
        }
        was_moving = moving;

        // Commands like `zero` block on purpose, so only count plain control ticks.
        if !ran_command && tick_start.elapsed() > OVERRUN {
            overruns += 1;
        }
        next_tick += LOOP_PERIOD;
        match next_tick.checked_duration_since(Instant::now()) {
            Some(d) => sleep(d),
            None => next_tick = Instant::now(), // behind schedule: resync
        }
    };

    if overruns > 0 {
        eprintln!(
            "note: {overruns} loop iteration(s) exceeded {} ms",
            OVERRUN.as_millis()
        );
    }
    drop(arm);
    println!("Motors disabled and adapter closed.");
    result
}

fn main() -> ExitCode {
    let args = match parse_args() {
        Ok(a) => a,
        Err(msg) => {
            eprintln!("{msg}");
            return ExitCode::from(2);
        }
    };

    if args.list {
        println!("Configured motors:");
        for c in config::ARM {
            println!(
                "  ID {:>3}  {:<13} {:<9} rated {:>5.1} Nm  peak {:>5.1} Nm",
                c.id,
                c.name,
                c.model.name(),
                c.model.rated_torque_nm(),
                c.model.peak_torque_nm()
            );
        }
        return ExitCode::SUCCESS;
    }
    if args.ids.is_empty() && !args.all {
        eprintln!("No motors selected. Pass --id <ID>... or --all.\n\n{HELP}");
        return ExitCode::from(2);
    }

    match run(args) {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("Error: {e}");
            ExitCode::FAILURE
        }
    }
}
