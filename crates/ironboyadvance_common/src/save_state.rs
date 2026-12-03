pub trait SaveState {
    type Snapshot;
    fn save_state(&self) -> Self::Snapshot;
    fn load_state(&mut self, snapshot: Self::Snapshot);
}
