use std::{error::Error, fs, time::Instant};

use ironboyadvance::{Console, ExecutionMode, InputRecording, RECORDING_UNIX_SECONDS, boot};
use ironboyadvance_gba::{CYCLES_PER_FRAME, FPS};

use crate::{IDLE_BUTTONS, fresh_temp_directory};

pub fn bench(
    mode: ExecutionMode,
    rom_buffer: &[u8],
    bios_buffer: &[u8],
    recording: &InputRecording,
) -> Result<(), Box<dyn Error>> {
    let directory = fresh_temp_directory()?;
    let rom_path = directory.join("program.gba");
    let mut system = boot(
        Console::Gba,
        &rom_path.to_string_lossy(),
        rom_buffer.to_vec(),
        bios_buffer.to_vec(),
        RECORDING_UNIX_SECONDS,
        mode,
    )?;

    let mut changes = recording.changes().iter().peekable();
    let mut buttons = IDLE_BUTTONS;
    let mut overshoot = 0;

    let start = Instant::now();
    for frame in 0..recording.frames() {
        while let Some(&(_, changed_buttons)) = changes.next_if(|&&(change_frame, _)| change_frame <= frame) {
            buttons = changed_buttons;
        }
        system.handle_pressed_buttons(buttons);
        overshoot = system.run(CYCLES_PER_FRAME, overshoot);
        system.clear_audio_buffer();
    }
    let elapsed = start.elapsed();

    fs::remove_dir_all(directory)?;

    let frames = recording.frames();
    let fps = frames as f64 / elapsed.as_secs_f64();
    println!(
        "{mode:?}: {frames} frames in {} ms: {fps:.1} fps ({:.2}x realtime)",
        elapsed.as_millis(),
        fps / f64::from(FPS)
    );

    Ok(())
}
