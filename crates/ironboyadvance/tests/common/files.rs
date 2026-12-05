use std::{
    env, fs,
    path::{Path, PathBuf},
    process,
    sync::atomic::{AtomicUsize, Ordering},
};

static TEMP_COUNT: AtomicUsize = AtomicUsize::new(0);

pub fn repo_path(relative_path: &str) -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..").join(relative_path)
}

pub fn fresh_temp_directory() -> PathBuf {
    let count = TEMP_COUNT.fetch_add(1, Ordering::Relaxed);
    let directory = env::temp_dir()
        .join("ironboyadvance-tests")
        .join(format!("{}-{}", process::id(), count));
    fs::create_dir_all(&directory).unwrap_or_else(|error| panic!("failed to create {directory:?}: {error}"));
    directory
}

pub fn remove_temp_directory(directory: &Path) {
    fs::remove_dir_all(directory).unwrap_or_else(|error| panic!("failed to remove {directory:?}: {error}"));
}
