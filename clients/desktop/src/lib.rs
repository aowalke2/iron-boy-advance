use std::{io, path::PathBuf};

use clap::{ArgAction, Parser};
use thiserror::Error;
use winit::event_loop::EventLoop;

mod app;
mod audio;
mod config;
mod emulator;
mod input;
mod logger;
mod video;
mod window;

use crate::{
    app::{Application, UserEvent},
    config::Config,
    logger::initialize_logger,
};
use ironboyadvance::{Console, detect_console};

const BASE_TITLE: &str = "Iron Boy Advance";

#[derive(Error, Debug)]
pub enum DesktopError {
    #[error("IO error: {0}")]
    IoError(#[from] io::Error),
    #[error("Failed to create event loop: {0}")]
    EventLoopError(#[from] winit::error::EventLoopError),
    #[error("Screenshot failed: {0}")]
    ScreenshotError(#[from] image::ImageError),
    #[error("Failed to boot emulator: {0}")]
    BootError(#[from] ironboyadvance::BootError),
    #[error("Emulator thread exited before it finished booting")]
    EmulatorThreadExited,
}

#[derive(Parser)]
#[command(name = "Iron Boy Advance")]
pub struct LaunchOptions {
    #[arg(short, long)]
    rom: Option<String>,
    #[arg(short, long, required = false)]
    bios: Option<String>,
    #[arg(short, long, action = ArgAction::SetTrue, required = false)]
    debug: bool,
    #[arg(short, long, action = ArgAction::SetTrue, required = false)]
    jit: bool,
    #[arg(long, requires = "rom")]
    record_inputs: Option<PathBuf>,
}

pub fn run(options: LaunchOptions) -> Result<(), DesktopError> {
    let log_guard = initialize_logger(options.debug);

    let mut config = Config::load().unwrap_or_default();

    if let Some(bios_path) = &options.bios {
        let console = match options.rom.as_deref() {
            Some(path) => emulator::read_rom(path).ok().and_then(|rom| detect_console(&rom)),
            None => Some(Console::Gba),
        };
        match console {
            Some(console) => {
                config.set_bios(console, bios_path);
                if let Err(e) = config.save() {
                    tracing::warn!("failed to persist boot rom path to config: {e}");
                }
            }
            None => tracing::warn!("not saving --bios: could not detect a console from --rom"),
        }
    }

    let event_loop = EventLoop::<UserEvent>::with_user_event().build()?;
    let proxy = event_loop.create_proxy();
    let mut app = Application::new(options, config, proxy);
    event_loop.run_app(&mut app)?;

    drop(log_guard);
    std::process::exit(0);
}
