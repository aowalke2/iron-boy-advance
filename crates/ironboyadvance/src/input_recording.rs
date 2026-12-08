use getset::{CopyGetters, Getters};
use thiserror::Error;

pub const RECORDING_UNIX_SECONDS: u64 = 1767225600;

const END_KEYWORD: &str = "end";
const ROM_KEYWORD: &str = "rom";
const BIOS_KEYWORD: &str = "bios";
const FNV_OFFSET_BASIS: u64 = 0xCBF2_9CE4_8422_2325;
const FNV_PRIME: u64 = 0x0000_0100_0000_01B3;

#[derive(Error, Debug)]
pub enum InputRecordingError {
    #[error("invalid input recording line {0}: {1:?}")]
    InvalidLine(usize, String),
    #[error("input recording has no frames")]
    Empty,
    #[error("input recording was made with a different rom")]
    RomMismatch,
    #[error("input recording was made with a different bios")]
    BiosMismatch,
}

#[derive(Debug, Clone, PartialEq, Eq, Getters, CopyGetters)]
pub struct InputRecording {
    #[getset(get = "pub")]
    changes: Vec<(usize, u16)>,
    #[getset(get_copy = "pub")]
    frames: usize,
    rom_fingerprint: Option<u64>,
    bios_fingerprint: Option<u64>,
}

fn fingerprint(bytes: &[u8]) -> u64 {
    bytes
        .iter()
        .fold(FNV_OFFSET_BASIS, |hash, &byte| (hash ^ byte as u64).wrapping_mul(FNV_PRIME))
}

fn parse_hex<T: TryFrom<u64>>(text: &str) -> Option<T> {
    u64::from_str_radix(text.trim_start_matches("0x"), 16)
        .ok()
        .and_then(|value| T::try_from(value).ok())
}

impl InputRecording {
    pub fn new(changes: Vec<(usize, u16)>, frames: usize) -> Self {
        Self {
            changes,
            frames,
            rom_fingerprint: None,
            bios_fingerprint: None,
        }
    }

    pub fn rom_line(rom: &[u8]) -> String {
        format!("{ROM_KEYWORD} {:#018X}", fingerprint(rom))
    }

    pub fn bios_line(bios: &[u8]) -> String {
        format!("{BIOS_KEYWORD} {:#018X}", fingerprint(bios))
    }

    pub fn change_line(frame: usize, buttons: u16) -> String {
        format!("{frame} {buttons:#06X}")
    }

    pub fn end_line(frames: usize) -> String {
        format!("{END_KEYWORD} {frames}")
    }

    pub fn parse(text: &str) -> Result<Self, InputRecordingError> {
        let mut changes = Vec::new();
        let mut end = None;
        let mut rom_fingerprint = None;
        let mut bios_fingerprint = None;

        for (index, line) in text.lines().enumerate() {
            let invalid_line = || InputRecordingError::InvalidLine(index + 1, line.to_string());
            let (first, second) = line.split_once(' ').ok_or_else(invalid_line)?;

            match first {
                END_KEYWORD => end = Some(second.parse().map_err(|_| invalid_line())?),
                ROM_KEYWORD => rom_fingerprint = Some(parse_hex(second).ok_or_else(invalid_line)?),
                BIOS_KEYWORD => bios_fingerprint = Some(parse_hex(second).ok_or_else(invalid_line)?),
                frame => {
                    let frame = frame.parse().map_err(|_| invalid_line())?;
                    let buttons = parse_hex(second).ok_or_else(invalid_line)?;
                    changes.push((frame, buttons));
                }
            }
        }

        let frames = end
            .or_else(|| changes.last().map(|&(frame, _)| frame + 1))
            .filter(|&frames| frames > 0)
            .ok_or(InputRecordingError::Empty)?;

        Ok(Self {
            changes,
            frames,
            rom_fingerprint,
            bios_fingerprint,
        })
    }

    pub fn verify(&self, rom: &[u8], bios: &[u8]) -> Result<(), InputRecordingError> {
        if self.rom_fingerprint.is_some_and(|expected| expected != fingerprint(rom)) {
            return Err(InputRecordingError::RomMismatch);
        }
        if self.bios_fingerprint.is_some_and(|expected| expected != fingerprint(bios)) {
            return Err(InputRecordingError::BiosMismatch);
        }
        Ok(())
    }
}
