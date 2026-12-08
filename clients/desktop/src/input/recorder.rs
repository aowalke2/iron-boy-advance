use std::{
    env,
    fs::{self, File},
    io::{self, Write},
    path::{Path, PathBuf},
    process,
};

use ironboyadvance::InputRecording;

use super::KEYPAD_IDLE;

pub(crate) struct InputRecorder {
    file: File,
    save_directory: PathBuf,
    previous_buttons: u16,
    frame: usize,
}

impl InputRecorder {
    pub(crate) fn create(path: &Path, rom: &[u8], bios: &[u8]) -> io::Result<Self> {
        if let Some(parent) = path.parent() {
            fs::create_dir_all(parent)?;
        }

        let save_directory = env::temp_dir().join(format!("ironboyadvance-recording-{}", process::id()));
        if save_directory.exists() {
            fs::remove_dir_all(&save_directory)?;
        }
        fs::create_dir_all(&save_directory)?;

        let mut file = File::create(path)?;
        writeln!(file, "{}", InputRecording::rom_line(rom))?;
        writeln!(file, "{}", InputRecording::bios_line(bios))?;

        Ok(Self {
            file,
            save_directory,
            previous_buttons: KEYPAD_IDLE,
            frame: 0,
        })
    }

    pub(crate) fn rom_path(&self) -> String {
        self.save_directory.join("program.gba").to_string_lossy().into_owned()
    }

    pub(crate) fn record_frame(&mut self, buttons: u16) {
        if buttons != self.previous_buttons {
            self.write_line(InputRecording::change_line(self.frame, buttons));
            self.previous_buttons = buttons;
        }
        self.frame += 1;
    }

    fn write_line(&mut self, line: String) {
        if let Err(e) = writeln!(self.file, "{line}") {
            tracing::warn!("failed to write input recording: {e}");
        }
    }
}

impl Drop for InputRecorder {
    fn drop(&mut self) {
        self.write_line(InputRecording::end_line(self.frame));
        if let Err(e) = fs::remove_dir_all(&self.save_directory) {
            tracing::warn!("failed to remove recording save directory: {e}");
        }
    }
}
