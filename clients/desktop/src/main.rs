use clap::Parser;

fn main() -> Result<(), desktop::DesktopError> {
    desktop::run(desktop::LaunchOptions::parse())?;
    Ok(())
}
