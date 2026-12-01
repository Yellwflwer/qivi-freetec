fn main() {
    if let Err(err) = nih_plug_xtask::main() {
        eprintln!("{err:?}");
        std::process::exit(1);
    }
}
