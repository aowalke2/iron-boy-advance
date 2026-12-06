use clap::{ArgAction, Parser};

#[derive(Parser)]
#[command(name = "Iron Boy Advance")]
struct DesktopCli {
    #[arg(short, long)]
    rom: Option<String>,
    #[arg(short, long, required = false)]
    bios: Option<String>,
    #[arg(short, long, action = ArgAction::SetTrue, required = false)]
    debug: bool,
    #[arg(short, long, action = ArgAction::SetTrue, required = false)]
    jit: bool,
}

fn main() -> Result<(), desktop::DesktopError> {
    let cli = DesktopCli::parse();
    desktop::run(cli.rom, cli.bios, cli.debug, cli.jit)?;
    Ok(())
}
